#pragma once
#include <Arduino.h>
#include <math.h>
#include "board_config.h"
#include "protocol.h"

// 50 kHz Fixed-Rate Q32.32 DDS Phase-Accumulator Stepper Engine.
// Supports smooth 0.0001 steps/s sidereal tracking AND 30-60 Hz Avata-2 velocity tracking
// with smooth acceleration clamping, trapezoidal relative moves, and dual-profile watchdog!

static const int64_t SD_PHASE_STEP = (int64_t)STARDRIVE_ISR_TICK_HZ * 65536LL; // 1.0 step/s * 1.0 s

struct AxisRuntime {
    volatile int32_t pos_steps;
    volatile int64_t vel_q16;         // Current velocity (steps/s * 65536)
    volatile int64_t cur_accel_q16_per_ms; // Jerk-limited S-curve current acceleration
    volatile int64_t target_vel_q16;  // Desired velocity in Velocity Mode
    volatile int64_t phase_acc;       // DDS phase accumulator
    volatile bool    has_rel_target;
    volatile int32_t rel_target_steps;
    volatile int64_t move_max_vel_q16;
    volatile int64_t move_accel_q16_per_ms;

    int64_t max_vel_q16;
    int64_t max_accel_q16_per_ms;
    int32_t soft_min_steps;
    int32_t soft_max_steps;
    bool    invert_dir;
    bool    use_soft_limits;
    bool    use_hard_limits;
    bool    endstop_active_high;
    bool    limit_block_pos_dir;
    bool    limit_block_both_dirs;
    bool    enabled;
    bool    step_pulse_active;
};

struct StepperEngine {
    AxisRuntime axes[STARDRIVE_AXIS_COUNT];
    volatile uint8_t enable_mask;
    volatile uint8_t motion_state;
    volatile uint8_t fault_flags;
    volatile uint8_t limit_fault_flag;
    volatile uint8_t watchdog_mode;
    volatile uint32_t last_host_ms;
    volatile uint16_t isr_subtick;

    void init() {
        enable_mask = 0;
        motion_state = STATE_IDLE;
        fault_flags = 0;
        limit_fault_flag = 0;
        watchdog_mode = WD_STRICT_FAST;
        last_host_ms = millis();
        isr_subtick = 0;

        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            pinMode(AXIS_STEP_PIN[i], OUTPUT);
            pinMode(AXIS_DIR_PIN[i], OUTPUT);
            pinMode(AXIS_EN_PIN[i], OUTPUT);
            digitalWrite(AXIS_STEP_PIN[i], LOW);
            digitalWrite(AXIS_DIR_PIN[i], LOW);
            digitalWrite(AXIS_EN_PIN[i], HIGH); // Active LOW -> disabled at boot!
            if (AXIS_ENDSTOP_PIN[i] >= 0) {
#if defined(ESP32)
                // ESP32 GPIO 34..39 are input-only with no internal pull-up
                pinMode(AXIS_ENDSTOP_PIN[i], (AXIS_ENDSTOP_PIN[i] >= 34) ? INPUT : INPUT_PULLUP);
#else
                pinMode(AXIS_ENDSTOP_PIN[i], INPUT_PULLUP);
#endif
            }

            AxisRuntime& a = axes[i];
            a.pos_steps = 0;
            a.vel_q16 = 0;
            a.cur_accel_q16_per_ms = 0;
            a.target_vel_q16 = 0;
            a.phase_acc = 0;
            a.has_rel_target = false;
            a.rel_target_steps = 0;
            a.max_vel_q16 = 40000LL * 65536LL;
            a.max_accel_q16_per_ms = (80000LL * 65536LL) / 1000LL;
            a.move_max_vel_q16 = a.max_vel_q16;
            a.move_accel_q16_per_ms = a.max_accel_q16_per_ms;
            a.soft_min_steps = -2000000000;
            a.soft_max_steps = 2000000000;
            a.invert_dir = false;
            a.use_soft_limits = false;
            a.use_hard_limits = false; // Default OFF for encoder-free/switchless Dobsonians!
            a.endstop_active_high = false;
            a.limit_block_pos_dir = false;
            a.limit_block_both_dirs = false;
            a.enabled = false;
            a.step_pulse_active = false;
        }
    }

    void set_enable_mask(uint8_t mask) {
        enable_mask = mask;
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            bool en = (mask & (1 << i)) != 0;
            axes[i].enabled = en;
            if (!en) {
                axes[i].vel_q16 = 0;
                axes[i].cur_accel_q16_per_ms = 0;
                axes[i].target_vel_q16 = 0;
                axes[i].has_rel_target = false;
            }
        }
        // Handle both individual EN pins (BTT E3 RRF) and shared EN pin (FYSETC E4)
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            bool pin_active = false;
            for (uint8_t j = 0; j < STARDRIVE_AXIS_COUNT; ++j) {
                if (AXIS_EN_PIN[j] == AXIS_EN_PIN[i] && axes[j].enabled) {
                    pin_active = true;
                }
            }
            digitalWrite(AXIS_EN_PIN[i], pin_active ? LOW : HIGH);
        }
        if (mask == 0) {
            motion_state = STATE_IDLE;
        }
    }

    void set_velocity(uint8_t wd_mode, const int32_t vel_q16_in[SD_MAX_AXES]) {
        watchdog_mode = wd_mode;
        last_host_ms = millis();
        motion_state = STATE_VELOCITY;
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            int64_t v = (int64_t)vel_q16_in[i];
            if (v > axes[i].max_vel_q16) v = axes[i].max_vel_q16;
            if (v < -axes[i].max_vel_q16) v = -axes[i].max_vel_q16;
            axes[i].has_rel_target = false;
            axes[i].move_accel_q16_per_ms = axes[i].max_accel_q16_per_ms;
            axes[i].target_vel_q16 = v;
        }
    }

    void move_relative(uint8_t axis_mask, const int32_t delta[SD_MAX_AXES], uint32_t max_vel_sps, uint32_t accel_sps2) {
        watchdog_mode = WD_STRICT_FAST;
        last_host_ms = millis();
        motion_state = STATE_RELATIVE_MOVE;
        int64_t mv = (int64_t)max_vel_sps * 65536LL;
        int64_t ma = ((int64_t)accel_sps2 * 65536LL) / 1000LL;
        if (ma < 65536LL) ma = 65536LL;
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            if (axis_mask & (1 << i)) {
                axes[i].rel_target_steps = axes[i].pos_steps + delta[i];
                axes[i].move_max_vel_q16 = (mv < axes[i].max_vel_q16) ? mv : axes[i].max_vel_q16;
                axes[i].move_accel_q16_per_ms = (ma < axes[i].max_accel_q16_per_ms) ? ma : axes[i].max_accel_q16_per_ms;
                axes[i].has_rel_target = true;
            }
        }
    }

    void stop(bool hard) {
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            axes[i].has_rel_target = false;
            axes[i].target_vel_q16 = 0;
            if (hard) {
                axes[i].vel_q16 = 0;
                axes[i].cur_accel_q16_per_ms = 0;
                axes[i].phase_acc = 0;
            }
        }
        motion_state = hard ? STATE_IDLE : STATE_DECELERATING;
    }

    bool is_endstop_triggered(uint8_t axis) const {
        if (axis >= STARDRIVE_AXIS_COUNT) return false;
        int8_t pin = AXIS_ENDSTOP_PIN[axis];
        if (pin < 0) return false;
        int level = digitalRead(pin);
        return axes[axis].endstop_active_high ? (level == HIGH) : (level == LOW);
    }

    uint8_t read_endstop_mask() const {
        uint8_t mask = 0;
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            if (is_endstop_triggered(i)) {
                mask |= (1U << i);
            }
        }
        return mask;
    }

    // 1 kHz motion ramp, optional hardware limit check, & watchdog loop
    void tick_1khz() {
        uint32_t now = millis();
        uint32_t timeout_ms = (watchdog_mode == WD_SIDEREAL_COAST) ? 45000UL : 350UL;
        if (motion_state == STATE_VELOCITY && (uint32_t)(now - last_host_ms) > timeout_ms) {
            stop(false);
        }

        bool any_moving = false;
        bool any_rel = false;
        bool any_limit_hit = false;
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            AxisRuntime& a = axes[i];
            if (!a.enabled) continue;

            int64_t desired_v = a.target_vel_q16;
            int64_t max_dv = a.move_accel_q16_per_ms;
            if (max_dv < 65536LL) max_dv = 65536LL;

            if (a.has_rel_target) {
                int32_t err = a.rel_target_steps - a.pos_steps;
                if (err == 0 && (a.vel_q16 > -max_dv && a.vel_q16 < max_dv)) {
                    a.vel_q16 = 0;
                    a.cur_accel_q16_per_ms = 0;
                    a.has_rel_target = false;
                    continue;
                }
                any_rel = true;
                // Slightly conservative braking envelope (0.82 * a) so S-curve jerk-down lands with zero overshoot
                float accel_sps2 = (float)a.move_accel_q16_per_ms * (820.0f / 65536.0f);
                float v_brake_sps = sqrtf(2.0f * accel_sps2 * (float)(err >= 0 ? err : -err));
                int64_t v_brake_q16 = (int64_t)(v_brake_sps * 65536.0f);
                if (v_brake_q16 > a.move_max_vel_q16) v_brake_q16 = a.move_max_vel_q16;
                if (v_brake_q16 < 65536LL && err != 0) v_brake_q16 = 65536LL;
                desired_v = (err >= 0) ? v_brake_q16 : -v_brake_q16;
            }

            // Optional hardware limit switch enforcement (great for high-speed drone gimbals!)
            if (a.use_hard_limits && is_endstop_triggered(i)) {
                any_limit_hit = true;
                bool block_pos = a.limit_block_both_dirs || a.limit_block_pos_dir;
                bool block_neg = a.limit_block_both_dirs || !a.limit_block_pos_dir;
                if ((block_pos && (desired_v > 0 || a.vel_q16 > 0))
                    || (block_neg && (desired_v < 0 || a.vel_q16 < 0))) {
                    a.vel_q16 = 0;
                    a.cur_accel_q16_per_ms = 0;
                    a.target_vel_q16 = 0;
                    a.has_rel_target = false;
                    continue;
                }
            }

            // Jerk-limited S-curve ramp:
            // - Relative moves / GoTo / Stop: smooth ~65 ms S-curve rise (gentle on heavy Dobsonian gears)
            // - Continuous Velocity mode: crisp ~12 ms S-curve (<1 frame lag for 60 Hz Avata 2 tracking!)
            int64_t dv = desired_v - a.vel_q16;
            int64_t target_acc = dv;
            if (target_acc > max_dv) target_acc = max_dv;
            else if (target_acc < -max_dv) target_acc = -max_dv;

            int64_t rise_ms = (a.has_rel_target || motion_state == STATE_DECELERATING) ? 65LL : 12LL;
            int64_t max_jerk = max_dv / rise_ms;
            if (max_jerk < 4096LL) max_jerk = 4096LL;

            int64_t da = target_acc - a.cur_accel_q16_per_ms;
            if (da > max_jerk) a.cur_accel_q16_per_ms += max_jerk;
            else if (da < -max_jerk) a.cur_accel_q16_per_ms -= max_jerk;
            else a.cur_accel_q16_per_ms = target_acc;

            int64_t step_dv = a.cur_accel_q16_per_ms;
            // Snap cleanly when within one tick of desired_v to prevent micro-oscillation
            if ((dv > 0 && step_dv >= dv) || (dv < 0 && step_dv <= dv) || (dv == 0 && (step_dv > -max_jerk && step_dv < max_jerk))) {
                a.vel_q16 = desired_v;
                a.cur_accel_q16_per_ms = 0;
            } else {
                a.vel_q16 += step_dv;
            }

            if (a.vel_q16 != 0) any_moving = true;
        }

        limit_fault_flag = any_limit_hit ? SD_FAULT_LIMIT : 0;

        if (motion_state == STATE_RELATIVE_MOVE && !any_rel && !any_moving) {
            motion_state = STATE_IDLE;
        } else if (motion_state == STATE_DECELERATING && !any_moving) {
            motion_state = STATE_IDLE;
        }
    }

    // 50 kHz Hardware Timer ISR: emits clean STEP/DIR edges via fixed-point DDS phase accumulator!
    inline void
#if defined(ESP32)
    IRAM_ATTR
#endif
    isr_tick_50khz() {
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            AxisRuntime& a = axes[i];
            if (a.step_pulse_active) {
                board_fast_step_low(i);
                a.step_pulse_active = false;
            }
            if (!a.enabled) continue;
            int64_t v = a.vel_q16;
            if (v == 0) continue;

            a.phase_acc += v;
            if (a.phase_acc >= SD_PHASE_STEP) {
                a.phase_acc -= SD_PHASE_STEP;
                if (a.use_soft_limits && a.pos_steps >= a.soft_max_steps) {
                    a.vel_q16 = 0;
                    a.has_rel_target = false;
                    continue;
                }
                board_fast_dir_write(i, !a.invert_dir);
#if defined(STARDRIVE_SHARED_DIR) && STARDRIVE_SHARED_DIR
                // TMC2209 requires >= 20 ns DIR-to-STEP setup; tiny delay ensures shared DIR settles cleanly
                __asm__ __volatile__("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop");
#endif
                board_fast_step_high(i);
                a.step_pulse_active = true;
                a.pos_steps++;
                if (a.has_rel_target && a.pos_steps == a.rel_target_steps) {
                    a.vel_q16 = 0;
                    a.has_rel_target = false;
                }
            } else if (a.phase_acc <= -SD_PHASE_STEP) {
                a.phase_acc += SD_PHASE_STEP;
                if (a.use_soft_limits && a.pos_steps <= a.soft_min_steps) {
                    a.vel_q16 = 0;
                    a.has_rel_target = false;
                    continue;
                }
                board_fast_dir_write(i, a.invert_dir);
#if defined(STARDRIVE_SHARED_DIR) && STARDRIVE_SHARED_DIR
                __asm__ __volatile__("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop");
#endif
                board_fast_step_high(i);
                a.step_pulse_active = true;
                a.pos_steps--;
                if (a.has_rel_target && a.pos_steps == a.rel_target_steps) {
                    a.vel_q16 = 0;
                    a.has_rel_target = false;
                }
            }
        }
    }
};
