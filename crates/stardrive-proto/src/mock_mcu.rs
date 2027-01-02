//! Physics-accurate in-memory 4-axis Stepper MCU simulator.
//!
//! Models:
//! - Exact COBS + CRC16 wire framing
//! - Smooth acceleration-clamped Velocity Mode & trapezoidal Relative Move Mode
//! - Watchdog enforcement (StrictFast 350ms vs SiderealCoast 45s)
//! - Optional realistic mechanical backlash per axis (for testing calibration & GoTo!)

use crate::cobs::{deframe_packet, frame_packet};
use crate::packet::{
    Command, DriverConfig, MotionState, PongInfo, Response, Telemetry, WatchdogMode, MAX_AXES,
};
use anyhow::Result;

#[derive(Debug, Clone)]
pub struct MockMcuConfig {
    pub max_vel_sps: [f64; MAX_AXES],
    pub max_accel_sps2: [f64; MAX_AXES],
    /// Simulated mechanical backlash per axis in microsteps (e.g. gear/belt play on reversal).
    pub backlash_steps: [f64; MAX_AXES],
}

impl Default for MockMcuConfig {
    fn default() -> Self {
        Self {
            max_vel_sps: [60_000.0; MAX_AXES],
            max_accel_sps2: [120_000.0; MAX_AXES],
            backlash_steps: [0.0; MAX_AXES],
        }
    }
}

#[derive(Debug, Clone)]
struct AxisSim {
    motor_steps: f64,
    /// Actual physical output shaft position after mechanical backlash play.
    output_steps: f64,
    /// Current play offset inside `[-backlash/2, +backlash/2]`.
    backlash_slack: f64,
    backlash_total: f64,
    vel_sps: f64,
    cur_accel_sps2: f64,
    target_vel_sps: f64,
    target_steps: Option<f64>,
    move_max_vel: f64,
    move_accel: f64,
    max_vel: f64,
    max_accel: f64,
    invert_dir: bool,
    soft_min: Option<f64>,
    soft_max: Option<f64>,
    use_hard_limits: bool,
    endstop_active_high: bool,
    limit_block_pos_dir: bool,
    limit_block_both_dirs: bool,
    endstop_triggered: bool,
    driver: DriverConfig,
}

impl AxisSim {
    fn new(axis: u8, max_vel: f64, max_accel: f64, backlash: f64) -> Self {
        Self {
            motor_steps: 0.0,
            output_steps: 0.0,
            backlash_slack: 0.0,
            backlash_total: backlash.max(0.0),
            vel_sps: 0.0,
            cur_accel_sps2: 0.0,
            target_vel_sps: 0.0,
            target_steps: None,
            move_max_vel: max_vel,
            move_accel: max_accel,
            max_vel,
            max_accel,
            invert_dir: false,
            soft_min: None,
            soft_max: None,
            use_hard_limits: false,
            endstop_active_high: false,
            limit_block_pos_dir: false,
            limit_block_both_dirs: false,
            endstop_triggered: false,
            driver: DriverConfig {
                axis,
                run_ma: 800,
                hold_ma: 400,
                microsteps: 64,
                stealth_chop: true,
            },
        }
    }

    fn advance(&mut self, dt_s: f64, enabled: bool) {
        if !enabled {
            self.vel_sps = 0.0;
            self.cur_accel_sps2 = 0.0;
            self.target_steps = None;
            return;
        }
        let max_a = self.move_accel.min(self.max_accel).max(10.0);
        let max_v = self.move_max_vel.min(self.max_vel).max(1.0);

        let desired_v = if let Some(tgt) = self.target_steps {
            let err = tgt - self.motor_steps;
            if err.abs() < 0.25 && self.vel_sps.abs() < max_a * dt_s * 1.5 {
                self.motor_steps = tgt;
                self.vel_sps = 0.0;
                self.cur_accel_sps2 = 0.0;
                self.target_steps = None;
                return;
            }
            // Conservative S-curve braking envelope (0.82 * max_a) for zero overshoot
            let v_brake = (2.0 * (0.82 * max_a) * err.abs()).sqrt().min(max_v);
            err.signum() * v_brake
        } else {
            self.target_vel_sps.clamp(-self.max_vel, self.max_vel)
        };

        // Optional hardware limit switch enforcement (with directional backoff!)
        if self.use_hard_limits && self.endstop_triggered {
            let block_pos = self.limit_block_both_dirs || self.limit_block_pos_dir;
            let block_neg = self.limit_block_both_dirs || !self.limit_block_pos_dir;
            if (block_pos && (desired_v > 0.0 || self.vel_sps > 0.0))
                || (block_neg && (desired_v < 0.0 || self.vel_sps < 0.0))
            {
                self.vel_sps = 0.0;
                self.cur_accel_sps2 = 0.0;
                self.target_vel_sps = 0.0;
                self.target_steps = None;
                return;
            }
        }

        // Jerk-limited S-curve acceleration ramp:
        // - Relative moves (GoTo slews): gentle ~65 ms S-curve rise for heavy telescope gears
        // - Velocity mode (60 Hz drone tracking / manual slew): crisp ~12 ms S-curve (<1 video frame lag)
        let dv = desired_v - self.vel_sps;
        let target_acc = (dv / dt_s.max(1e-4)).clamp(-max_a, max_a);
        let rise_s = if self.target_steps.is_some() { 0.065 } else { 0.012 };
        let max_jerk = (max_a / rise_s).max(500.0);
        let da = target_acc - self.cur_accel_sps2;
        let max_da = max_jerk * dt_s;
        if da.abs() <= max_da {
            self.cur_accel_sps2 = target_acc;
        } else {
            self.cur_accel_sps2 += da.signum() * max_da;
        }
        let step_dv = self.cur_accel_sps2 * dt_s;
        if (dv > 0.0 && step_dv >= dv) || (dv < 0.0 && step_dv <= dv) || dv.abs() < 1e-6 {
            self.vel_sps = desired_v;
            if dv.abs() < 1e-6 {
                self.cur_accel_sps2 = 0.0;
            }
        } else {
            self.vel_sps += step_dv;
        }

        let mut d_steps = self.vel_sps * dt_s;
        if let Some(tgt) = self.target_steps {
            let rem = tgt - self.motor_steps;
            if (rem > 0.0 && d_steps > rem) || (rem < 0.0 && d_steps < rem) {
                d_steps = rem;
                self.vel_sps = 0.0;
                self.target_steps = None;
            }
        }

        let next_motor = self.motor_steps + d_steps;
        if let Some(lo) = self.soft_min {
            if next_motor < lo {
                self.vel_sps = 0.0;
                self.target_steps = None;
                return;
            }
        }
        if let Some(hi) = self.soft_max {
            if next_motor > hi {
                self.vel_sps = 0.0;
                self.target_steps = None;
                return;
            }
        }
        self.motor_steps = next_motor;

        // Propagate motor shaft delta through mechanical backlash into real telescope/gimbal shaft
        if self.backlash_total <= 1e-6 {
            self.output_steps += d_steps;
        } else {
            let half = self.backlash_total * 0.5;
            let new_slack = self.backlash_slack + d_steps;
            if new_slack > half {
                self.output_steps += new_slack - half;
                self.backlash_slack = half;
            } else if new_slack < -half {
                self.output_steps += new_slack + half;
                self.backlash_slack = -half;
            } else {
                self.backlash_slack = new_slack;
            }
        }
    }
}

/// Complete simulated StarDrive MCU supporting real wire-protocol exchange and time-stepping.
#[derive(Debug, Clone)]
pub struct MockMcu {
    axes: [AxisSim; MAX_AXES],
    enable_mask: u8,
    state: MotionState,
    watchdog_mode: WatchdogMode,
    time_s: f64,
    last_host_packet_s: f64,
    fault_flags: u8,
}

impl Default for MockMcu {
    fn default() -> Self {
        Self::new(MockMcuConfig::default())
    }
}

impl MockMcu {
    pub fn new(cfg: MockMcuConfig) -> Self {
        Self {
            axes: [
                AxisSim::new(0, cfg.max_vel_sps[0], cfg.max_accel_sps2[0], cfg.backlash_steps[0]),
                AxisSim::new(1, cfg.max_vel_sps[1], cfg.max_accel_sps2[1], cfg.backlash_steps[1]),
                AxisSim::new(2, cfg.max_vel_sps[2], cfg.max_accel_sps2[2], cfg.backlash_steps[2]),
                AxisSim::new(3, cfg.max_vel_sps[3], cfg.max_accel_sps2[3], cfg.backlash_steps[3]),
            ],
            enable_mask: 0,
            state: MotionState::Idle,
            watchdog_mode: WatchdogMode::StrictFast,
            time_s: 0.0,
            last_host_packet_s: 0.0,
            fault_flags: 0,
        }
    }

    /// Physical output position (after backlash) in microsteps — what the sky/camera actually sees!
    pub fn physical_output_steps(&self, axis: usize) -> f64 {
        let s = self.axes[axis].output_steps;
        if self.axes[axis].invert_dir { -s } else { s }
    }

    pub fn motor_steps(&self, axis: usize) -> i32 {
        self.axes[axis].motor_steps.round() as i32
    }

    pub fn driver_config(&self, axis: usize) -> DriverConfig {
        self.axes[axis].driver
    }

    /// Inject a simulated hardware limit switch state for bench/unit testing.
    pub fn set_endstop_triggered(&mut self, axis: usize, triggered: bool) {
        if axis < MAX_AXES {
            self.axes[axis].endstop_triggered = triggered;
        }
    }

    /// Advance simulated hardware time by `dt_s` in small sub-steps (e.g. 1 ms resolution).
    pub fn step_time(&mut self, dt_s: f64) {
        let steps = ((dt_s / 0.001).ceil() as usize).max(1);
        let sub_dt = dt_s / (steps as f64);
        for _ in 0..steps {
            self.time_s += sub_dt;

            // Enforce MCU deadman watchdog (StrictFast=0.35s, SiderealCoast=45.0s)
            let timeout_s = match self.watchdog_mode {
                WatchdogMode::StrictFast => 0.35,
                WatchdogMode::SiderealCoast => 45.0,
            };
            if self.state == MotionState::Velocity && (self.time_s - self.last_host_packet_s) > timeout_s {
                self.state = MotionState::Decelerating;
                for ax in &mut self.axes {
                    ax.target_vel_sps = 0.0;
                    ax.target_steps = None;
                }
            }

            let mut any_moving = false;
            let mut any_rel = false;
            let mut any_limit_hit = false;
            for (i, ax) in self.axes.iter_mut().enumerate() {
                let en = (self.enable_mask & (1 << i)) != 0;
                if en && ax.use_hard_limits && ax.endstop_triggered {
                    any_limit_hit = true;
                }
                ax.advance(sub_dt, en);
                if ax.vel_sps.abs() > 1e-3 || ax.target_steps.is_some() {
                    any_moving = true;
                }
                if ax.target_steps.is_some() {
                    any_rel = true;
                }
            }
            if any_limit_hit {
                self.fault_flags |= crate::packet::FAULT_LIMIT;
            } else {
                self.fault_flags &= !crate::packet::FAULT_LIMIT;
            }

            if self.state == MotionState::RelativeMove && !any_rel && !any_moving {
                self.state = MotionState::Idle;
            } else if self.state == MotionState::Decelerating && !any_moving {
                self.state = MotionState::Idle;
            }
        }
    }

    /// Process a COBS+CRC16 wire frame identically to the real MCU firmware and return framed response.
    pub fn handle_wire_frame(&mut self, rx_frame: &[u8]) -> Result<Vec<u8>> {
        let payload = deframe_packet(rx_frame)?;
        let (seq, cmd) = Command::decode_payload(&payload)?;
        let rsp = self.handle_command(seq, cmd);
        Ok(frame_packet(&rsp.encode_payload()))
    }

    pub fn handle_command(&mut self, seq: u8, cmd: Command) -> Response {
        self.last_host_packet_s = self.time_s;
        match cmd {
            Command::Ping => Response::Pong {
                seq,
                info: PongInfo {
                    board_id: 99,
                    fw_major: 0,
                    fw_minor: 1,
                    isr_tick_hz: 50_000,
                    axis_count: MAX_AXES as u8,
                    uptime_ms: (self.time_s * 1000.0) as u32,
                },
            },
            Command::EnableAxes { enable_mask } => {
                self.enable_mask = enable_mask;
                if enable_mask == 0 {
                    self.state = MotionState::Idle;
                    for ax in &mut self.axes {
                        ax.vel_sps = 0.0;
                        ax.target_vel_sps = 0.0;
                        ax.target_steps = None;
                    }
                }
                Response::Ack { seq, cmd: crate::packet::CMD_ENABLE_AXES }
            }
            Command::SetVelocity { watchdog, vel_sps } => {
                self.watchdog_mode = watchdog;
                self.state = MotionState::Velocity;
                for (i, ax) in self.axes.iter_mut().enumerate() {
                    ax.target_steps = None;
                    ax.move_max_vel = ax.max_vel;
                    ax.move_accel = ax.max_accel;
                    ax.target_vel_sps = vel_sps[i];
                }
                Response::Ack { seq, cmd: crate::packet::CMD_SET_VELOCITY }
            }
            Command::MoveRel {
                axis_mask,
                delta_steps,
                max_vel_sps,
                accel_sps2,
            } => {
                self.watchdog_mode = WatchdogMode::StrictFast;
                self.state = MotionState::RelativeMove;
                for (i, ax) in self.axes.iter_mut().enumerate() {
                    if (axis_mask & (1 << i)) != 0 {
                        ax.target_steps = Some(ax.motor_steps + delta_steps[i] as f64);
                        ax.move_max_vel = (max_vel_sps as f64).min(ax.max_vel);
                        ax.move_accel = (accel_sps2 as f64).min(ax.max_accel);
                    }
                }
                Response::Ack { seq, cmd: crate::packet::CMD_MOVE_REL }
            }
            Command::Stop { hard } => {
                for ax in &mut self.axes {
                    ax.target_vel_sps = 0.0;
                    ax.target_steps = None;
                    if hard {
                        ax.vel_sps = 0.0;
                    }
                }
                self.state = if hard { MotionState::Idle } else { MotionState::Decelerating };
                Response::Ack { seq, cmd: crate::packet::CMD_STOP }
            }
            Command::SetLimits(lim) => {
                let idx = lim.axis as usize;
                if idx < MAX_AXES {
                    let ax = &mut self.axes[idx];
                    ax.max_vel = lim.max_vel_sps as f64;
                    ax.max_accel = lim.max_accel_sps2 as f64;
                    ax.invert_dir = lim.invert_dir;
                    ax.use_hard_limits = lim.use_hard_limits;
                    ax.endstop_active_high = lim.endstop_active_high;
                    ax.limit_block_pos_dir = lim.limit_block_pos_dir;
                    ax.limit_block_both_dirs = lim.limit_block_both_dirs;
                    if lim.use_soft_limits {
                        ax.soft_min = Some(lim.soft_min_steps as f64);
                        ax.soft_max = Some(lim.soft_max_steps as f64);
                    } else {
                        ax.soft_min = None;
                        ax.soft_max = None;
                    }
                }
                Response::Ack { seq, cmd: crate::packet::CMD_SET_LIMITS }
            }
            Command::ConfigDriver(cfg) => {
                let idx = cfg.axis as usize;
                if idx < MAX_AXES {
                    self.axes[idx].driver = cfg;
                }
                Response::Ack { seq, cmd: crate::packet::CMD_CONFIG_TMC }
            }
            Command::GetTelemetry => {
                let mut pos_steps = [0i32; MAX_AXES];
                let mut vel_sps = [0.0; MAX_AXES];
                let mut endstop_mask = 0u8;
                for i in 0..MAX_AXES {
                    pos_steps[i] = self.axes[i].motor_steps.round() as i32;
                    vel_sps[i] = self.axes[i].vel_sps;
                    if self.axes[i].endstop_triggered {
                        endstop_mask |= 1 << i;
                    }
                }
                Response::Telemetry {
                    seq,
                    telemetry: Telemetry {
                        state: self.state,
                        fault_flags: self.fault_flags,
                        endstop_mask,
                        enable_mask: self.enable_mask,
                        uptime_ms: (self.time_s * 1000.0) as u32,
                        pos_steps,
                        vel_sps,
                    },
                }
            }
            Command::Heartbeat => Response::Ack { seq, cmd: crate::packet::CMD_HEARTBEAT },
            Command::ReadTmc { axis, reg } => Response::TmcReg {
                seq,
                axis,
                reg,
                ok: true,
                value: if reg == 0x06 { 0x2100_0000 } else { 0 },
            },
            Command::SetWifi { .. } => Response::Ack {
                seq,
                cmd: crate::packet::CMD_SET_WIFI,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mock_mcu_enforces_strict_vs_sidereal_coast_watchdog() {
        let mut mcu = MockMcu::default();
        mcu.handle_command(1, Command::EnableAxes { enable_mask: 0b0011 });

        // StrictFast stops after 0.35s without host heartbeat (safe for drone/slews!)
        mcu.handle_command(
            2,
            Command::SetVelocity {
                watchdog: WatchdogMode::StrictFast,
                vel_sps: [1000.0, 0.0, 0.0, 0.0],
            },
        );
        mcu.step_time(0.10);
        assert!(mcu.axes[0].vel_sps > 900.0);
        mcu.step_time(0.60);
        assert!(mcu.axes[0].vel_sps.abs() < 1.0);

        // SiderealCoast smoothly holds slow tracking for 30s (Pi-free iPhone travel mode!)
        mcu.handle_command(
            3,
            Command::SetVelocity {
                watchdog: WatchdogMode::SiderealCoast,
                vel_sps: [15.0, -4.0, 0.0, 0.0],
            },
        );
        mcu.step_time(20.0);
        assert!((mcu.axes[0].vel_sps - 15.0).abs() < 0.01);
        mcu.step_time(30.0); // exceeds 45s -> ramps down cleanly
        assert!(mcu.axes[0].vel_sps.abs() < 0.1);
    }

    #[test]
    fn mock_mcu_enforces_optional_hard_limit_switches_and_directional_backoff() {
        let mut mcu = MockMcu::default();
        mcu.handle_command(1, Command::EnableAxes { enable_mask: 0b0011 });

        // Default: use_hard_limits = false -> switch state does NOT block motion (Dobsonian safe!)
        mcu.set_endstop_triggered(0, true);
        mcu.handle_command(
            2,
            Command::SetVelocity {
                watchdog: WatchdogMode::StrictFast,
                vel_sps: [-2000.0, 0.0, 0.0, 0.0],
            },
        );
        mcu.step_time(0.10);
        assert!(mcu.axes[0].vel_sps < -1500.0);

        // Enable optional hardware limit on Axis 0 blocking NEGATIVE travel (drone gimbal min stop)
        mcu.handle_command(
            3,
            Command::SetLimits(crate::packet::AxisLimits {
                axis: 0,
                max_vel_sps: 40_000,
                max_accel_sps2: 80_000,
                soft_min_steps: -1_000_000,
                soft_max_steps: 1_000_000,
                invert_dir: false,
                use_soft_limits: false,
                use_hard_limits: true,
                endstop_active_high: false,
                limit_block_pos_dir: false,
                limit_block_both_dirs: false,
            }),
        );
        mcu.step_time(0.02);
        assert_eq!(mcu.axes[0].vel_sps, 0.0, "negative motion into triggered limit must halt immediately");
        assert_ne!(mcu.fault_flags & crate::packet::FAULT_LIMIT, 0);

        // Backoff in POSITIVE direction must STILL work cleanly!
        mcu.handle_command(
            4,
            Command::SetVelocity {
                watchdog: WatchdogMode::StrictFast,
                vel_sps: [1500.0, 0.0, 0.0, 0.0],
            },
        );
        mcu.step_time(0.10);
        assert!(mcu.axes[0].vel_sps > 1000.0, "positive backoff away from min limit must succeed");

        // Clearing switch clears FAULT_LIMIT
        mcu.set_endstop_triggered(0, false);
        mcu.step_time(0.01);
        assert_eq!(mcu.fault_flags & crate::packet::FAULT_LIMIT, 0);
    }
}
