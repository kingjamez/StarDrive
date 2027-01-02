#pragma once
#include <Arduino.h>
#include "board_config.h"

// Zero-dependency Trinamic Driver Configurator:
// - TMC2209 Single-Wire UART (BTT E3 RRF per-axis GPIO bitbang; FYSETC E4 / MaxESP4 shared Serial2)
// - TMC2130 / TMC5160 40-bit SPI Mode 3 (OnStep MaxESP3 soft-SPI MOSI=13, SCK=14, MISO=4, CS=23/5)

static uint8_t tmc_microsteps_to_mres(uint16_t usteps) {
    switch (usteps) {
        case 256: return 0;
        case 128: return 1;
        case 64:  return 2;
        case 32:  return 3;
        case 16:  return 4;
        case 8:   return 5;
        case 4:   return 6;
        case 2:   return 7;
        default:  return 8; // full step
    }
}

static uint8_t tmc_ma_to_cs(uint16_t ma, bool vsense, float rsense_ohm, bool add_internal_20mohm) {
    // TMC2209/TMC2130: I_rms = ((CS + 1) / 32) * (V_fs / (R_sense + 0.02)) * (1 / sqrt(2))
    // TMC5160:         I_rms = ((CS + 1) / 32) * (0.325 / R_sense) * (1 / sqrt(2))
    float vfs = vsense ? 0.180f : 0.325f;
    float r_eff = rsense_ohm + (add_internal_20mohm ? 0.02f : 0.0f);
    float cs_f = ((float)ma / 1000.0f) * 1.41421356f * r_eff * 32.0f / vfs - 1.0f;
    int cs = (int)(cs_f + 0.5f);
    if (cs < 0) cs = 0;
    if (cs > 31) cs = 31;
    return (uint8_t)cs;
}

#if defined(STARDRIVE_TMC_SPI) && STARDRIVE_TMC_SPI

// --- TMC2130 / TMC5160 40-bit Software SPI (Mode 3: CPOL=1, CPHA=1) ---

static uint8_t tmc_spi_transfer40(uint8_t cs_pin, uint8_t addr_byte, uint32_t tx_data, uint32_t* rx_data) {
    uint8_t rx_status = 0;
    uint32_t rx = 0;

    digitalWrite(STARDRIVE_TMC_SPI_SCK_PIN, HIGH);
    digitalWrite(cs_pin, LOW);
    delayMicroseconds(5);

    for (int i = 7; i >= 0; --i) {
        digitalWrite(STARDRIVE_TMC_SPI_SCK_PIN, LOW);
        digitalWrite(STARDRIVE_TMC_SPI_MOSI_PIN, (addr_byte >> i) & 1);
        delayMicroseconds(5);
        digitalWrite(STARDRIVE_TMC_SPI_SCK_PIN, HIGH);
        if (digitalRead(STARDRIVE_TMC_SPI_MISO_PIN)) {
            rx_status |= (1U << i);
        }
        delayMicroseconds(5);
    }

    for (int i = 31; i >= 0; --i) {
        digitalWrite(STARDRIVE_TMC_SPI_SCK_PIN, LOW);
        digitalWrite(STARDRIVE_TMC_SPI_MOSI_PIN, (tx_data >> i) & 1UL);
        delayMicroseconds(5);
        digitalWrite(STARDRIVE_TMC_SPI_SCK_PIN, HIGH);
        if (digitalRead(STARDRIVE_TMC_SPI_MISO_PIN)) {
            rx |= (1UL << i);
        }
        delayMicroseconds(5);
    }

    digitalWrite(cs_pin, HIGH);
    delayMicroseconds(10);
    if (rx_data) *rx_data = rx;
    return rx_status;
}

static void tmc_spi_write_reg(uint8_t axis, uint8_t reg, uint32_t value) {
    if (axis >= STARDRIVE_AXIS_COUNT) return;
    int8_t cs = AXIS_TMC_CS_PIN[axis];
    if (cs < 0) return;
    uint32_t dummy = 0;
    tmc_spi_transfer40((uint8_t)cs, reg | 0x80, value, &dummy);
}

static bool tmc_read_reg(uint8_t axis, uint8_t reg, uint32_t* out_val) {
    *out_val = 0;
    if (axis >= STARDRIVE_AXIS_COUNT) return false;
    int8_t cs = AXIS_TMC_CS_PIN[axis];
    if (cs < 0) return false;
    uint32_t dummy = 0;
    uint32_t val = 0;
    // Trinamic SPI read is pipelined: 1st transfer latches register address, 2nd clocks out value
    tmc_spi_transfer40((uint8_t)cs, reg & 0x7F, 0, &dummy);
    uint8_t st = tmc_spi_transfer40((uint8_t)cs, reg & 0x7F, 0, &val);
    if ((st == 0x00 && val == 0x00000000UL) || (st == 0xFF && val == 0xFFFFFFFFUL)) {
        return false;
    }
    *out_val = val;
    return true;
}

static void tmc_init_bus() {
    pinMode(STARDRIVE_TMC_SPI_MOSI_PIN, OUTPUT);
    pinMode(STARDRIVE_TMC_SPI_SCK_PIN, OUTPUT);
    pinMode(STARDRIVE_TMC_SPI_MISO_PIN, INPUT);
    digitalWrite(STARDRIVE_TMC_SPI_MOSI_PIN, LOW);
    digitalWrite(STARDRIVE_TMC_SPI_SCK_PIN, HIGH); // Mode 3 idle HIGH
    for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
        if (AXIS_TMC_CS_PIN[i] >= 0) {
            pinMode(AXIS_TMC_CS_PIN[i], OUTPUT);
            digitalWrite(AXIS_TMC_CS_PIN[i], HIGH);
        }
    }
}

static void tmc_configure_axis(
    uint8_t axis,
    uint16_t run_ma,
    uint16_t hold_ma,
    uint16_t microsteps,
    bool stealth_chop
) {
    if (axis >= STARDRIVE_AXIS_COUNT) return;
    if (AXIS_TMC_CS_PIN[axis] < 0) return;

    // Auto-detect TMC5160 (IOIN version 0x30) vs TMC2130 (IOIN version 0x11)
    uint32_t ioin = 0;
    bool got_ioin = tmc_read_reg(axis, 0x04, &ioin);
    uint8_t ver = got_ioin ? (uint8_t)((ioin >> 24) & 0xFF) : 0x11;
    bool is_5160 = (ver == 0x30);

    bool vsense = (!is_5160) && (run_ma <= 1050);
    float rsense = is_5160 ? 0.075f : STARDRIVE_TMC_RSENSE_OHM;
    uint8_t mres = tmc_microsteps_to_mres(microsteps);

    uint8_t irun = 0;
    uint8_t ihold = 0;
    if (is_5160) {
        // TMC5160: use GLOBAL_SCALER (0x0B) so IRUN stays high (~28/31) for 4x finer microstep sine resolution!
        float i_fs_ma = (325.0f / rsense) * 0.70710678f; // ~3064 mA for 0.075 ohm
        float gs_f = 256.0f * ((float)run_ma / (i_fs_ma * (29.0f / 32.0f)));
        int gs = (int)(gs_f + 0.5f);
        if (gs < 32) gs = 32;
        uint8_t gs_reg = (gs >= 256) ? 0 : (uint8_t)gs;
        float eff_gs = (gs_reg == 0) ? 256.0f : (float)gs_reg;
        float scale_ma = i_fs_ma * (eff_gs / 256.0f);
        int ir = (int)(((float)run_ma / scale_ma) * 32.0f - 0.5f);
        int ih = (int)(((float)hold_ma / scale_ma) * 32.0f - 0.5f);
        if (ir < 1) ir = 1;
        if (ir > 31) ir = 31;
        if (ih < 0) ih = 0;
        if (ih > 31) ih = 31;
        irun = (uint8_t)ir;
        ihold = (uint8_t)ih;
        tmc_spi_write_reg(axis, 0x0B, (uint32_t)gs_reg);
        // Clear sticky GSTAT flags (reset / uv_cp)
        tmc_spi_write_reg(axis, 0x01, 0x07UL);
    } else {
        irun = tmc_ma_to_cs(run_ma, vsense, rsense, true);
        ihold = tmc_ma_to_cs(hold_ma, vsense, rsense, true);
    }

    // GCONF (0x00): bit 0 = recalibrate, bit 2 = en_pwm_mode (1 = stealthChop on TMC2130/TMC5160)
    uint32_t gconf = stealth_chop ? ((1UL << 2) | 1UL) : 1UL;
    tmc_spi_write_reg(axis, 0x00, gconf);

    // IHOLD_IRUN (0x10): IHOLD[4:0], IRUN[12:8], IHOLDDELAY[19:16]=6
    uint32_t ihold_irun = (uint32_t)ihold | ((uint32_t)irun << 8) | (6UL << 16);
    tmc_spi_write_reg(axis, 0x10, ihold_irun);

    // TPOWERDOWN (0x11) = 10; TPWMTHRS (0x13) = 75 (~180 RPM @ 12MHz internal clock):
    // stays 100% whisper-quiet stealthChop for tracking & slow/med slews, and automatically
    // switches to high-torque spreadCycle above ~180 RPM so fast GoTo slews don't stall!
    tmc_spi_write_reg(axis, 0x11, 10UL);
    tmc_spi_write_reg(axis, 0x13, stealth_chop ? 75UL : 0UL);
    tmc_spi_write_reg(axis, 0x15, 0UL); // THIGH = 0

    // PWMCONF (0x70): 35.1 kHz ultrasonic PWM (pwm_freq=1), autoscale+autograd, seeded grad/ofs
    uint32_t pwmconf = is_5160 ? 0xC40D0E24UL : 0x00050480UL;
    tmc_spi_write_reg(axis, 0x70, pwmconf);

    // CHOPCONF (0x6C): toff=3, hstrt=4, hend=1, tbl=2 (36 clk), vsense (bit 17), mres[27:24], intpol=1 (bit 28)
    uint32_t chopconf = 3UL | (4UL << 4) | (4UL << 7) | (2UL << 15) | ((uint32_t)mres << 24) | (1UL << 28);
    if (vsense) chopconf |= (1UL << 17);
    tmc_spi_write_reg(axis, 0x6C, chopconf);

    // COOLCONF (0x6D): StallGuard2 sensitivity (SGT = +6 balanced for telescope gears, sfilt = 1)
    uint32_t coolconf = (6UL << 16) | (1UL << 24);
    tmc_spi_write_reg(axis, 0x6D, coolconf);
}

// Poll TMC5160 / TMC2130 DRV_STATUS (0x6F) & GSTAT (0x01) -> SD_FAULT_* bitmask
static uint8_t tmc_poll_health(uint8_t enable_mask, const volatile int64_t* vel_q16_arr) {
    uint8_t flags = 0;
    for (uint8_t ax = 0; ax < STARDRIVE_AXIS_COUNT; ++ax) {
        if (AXIS_TMC_CS_PIN[ax] < 0) continue;
        bool en = (enable_mask & (1U << ax)) != 0;
        uint32_t drv = 0;
        if (tmc_read_reg(ax, 0x6F, &drv)) {
            bool otpw = ((drv >> 26) & 1UL) != 0;
            bool ot   = ((drv >> 25) & 1UL) != 0;
            bool s2g  = (((drv >> 27) & 3UL) != 0) || (((drv >> 12) & 3UL) != 0);
            bool ol   = ((drv >> 29) & 3UL) != 0;
            bool sg   = ((drv >> 24) & 1UL) != 0;
            bool stst = ((drv >> 31) & 1UL) != 0;
            if (otpw) flags |= SD_FAULT_OTPW;
            if (ot)   flags |= SD_FAULT_OT;
            if (s2g)  flags |= SD_FAULT_SHORT;
            if (en && !stst && ol) flags |= SD_FAULT_OPEN_LOAD;
            int64_t v = vel_q16_arr[ax];
            if (v < 0) v = -v;
            if (en && !stst && v > (200LL * 65536LL) && sg) {
                flags |= SD_FAULT_STALL;
            }
        }
        uint32_t gstat = 0;
        if (tmc_read_reg(ax, 0x01, &gstat)) {
            if ((gstat & 0x04UL) != 0) {
                flags |= SD_FAULT_UV_CP;
            }
        }
    }
    return flags;
}

#else

// --- TMC2209 Single-Wire UART ---

static inline uint8_t tmc_crc8(const uint8_t* data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; ++i) {
        uint8_t b = data[i];
        for (uint8_t j = 0; j < 8; ++j) {
            if ((crc >> 7) ^ (b & 0x01)) {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            } else {
                crc = (uint8_t)(crc << 1);
            }
            b >>= 1;
        }
    }
    return crc;
}

#if !STARDRIVE_TMC_SHARED_HW_UART
// Clean bit-banged TX-only 57600 baud (17.36 us/bit) — works on ANY STM32/RP2040 GPIO pin!
static void tmc_bitbang_tx_byte(uint32_t pin, uint8_t b) {
    const uint32_t bit_us = 17; // ~58800 baud (well within TMC2209 autobaud +/- 5% spec!)
    noInterrupts();
    digitalWrite(pin, LOW); // start bit
    delayMicroseconds(bit_us);
    for (int i = 0; i < 8; ++i) {
        digitalWrite(pin, (b & (1 << i)) ? HIGH : LOW);
        delayMicroseconds(bit_us);
    }
    digitalWrite(pin, HIGH); // stop bit
    delayMicroseconds(bit_us);
    interrupts();
}
#endif

static void tmc2209_write_reg(uint8_t axis, uint8_t reg, uint32_t value) {
    if (axis >= STARDRIVE_AXIS_COUNT) return;
    uint8_t datagram[8];
    datagram[0] = 0x05; // Trinamic sync nibble
    datagram[1] = AXIS_TMC_ADDR[axis] & 0x03;
    datagram[2] = reg | 0x80; // Write bit
    datagram[3] = (uint8_t)((value >> 24) & 0xFF);
    datagram[4] = (uint8_t)((value >> 16) & 0xFF);
    datagram[5] = (uint8_t)((value >> 8) & 0xFF);
    datagram[6] = (uint8_t)(value & 0xFF);
    datagram[7] = tmc_crc8(datagram, 7);

#if STARDRIVE_TMC_SHARED_HW_UART
    Serial2.write(datagram, 8);
    Serial2.flush();
    delayMicroseconds(200);
#else
    uint32_t pin = AXIS_UART_PIN[axis];
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
    delayMicroseconds(50);
    for (int i = 0; i < 8; ++i) {
        tmc_bitbang_tx_byte(pin, datagram[i]);
    }
    delayMicroseconds(100);
#endif
}

static void tmc_init_bus() {
#if STARDRIVE_TMC_SHARED_HW_UART
    Serial2.begin(115200, SERIAL_8N1, STARDRIVE_TMC_UART_RX_PIN, STARDRIVE_TMC_UART_TX_PIN);
#endif
}

static void tmc_configure_axis(
    uint8_t axis,
    uint16_t run_ma,
    uint16_t hold_ma,
    uint16_t microsteps,
    bool stealth_chop
) {
    if (axis >= STARDRIVE_AXIS_COUNT) return;
    bool vsense = (run_ma <= 1050);
    uint8_t irun = tmc_ma_to_cs(run_ma, vsense, STARDRIVE_TMC_RSENSE_OHM, true);
    uint8_t ihold = tmc_ma_to_cs(hold_ma, vsense, STARDRIVE_TMC_RSENSE_OHM, true);
    uint8_t mres = tmc_microsteps_to_mres(microsteps);

    // GCONF (0x00): I_scale_analog=0, pdn_disable=1 (bit 6), mstep_reg_select=1 (bit 7),
    // en_spreadCycle (bit 2) = !stealth_chop, multistep_filt=1 (bit 8)
    uint32_t gconf = (1UL << 6) | (1UL << 7) | (1UL << 8);
    if (!stealth_chop) gconf |= (1UL << 2);
    tmc2209_write_reg(axis, 0x00, gconf);

    // IHOLD_IRUN (0x10): IHOLD[4:0], IRUN[12:8], IHOLDDELAY[19:16]=6
    uint32_t ihold_irun = (uint32_t)ihold | ((uint32_t)irun << 8) | (6UL << 16);
    tmc2209_write_reg(axis, 0x10, ihold_irun);

    // CHOPCONF (0x6C): toff=3, hstrt=5, hend=0, tbl=2, vsense (bit 17), mres[27:24], intpol=1 (bit 28)
    uint32_t chopconf = 3UL | (5UL << 4) | (2UL << 15) | ((uint32_t)mres << 24) | (1UL << 28);
    if (vsense) chopconf |= (1UL << 17);
    tmc2209_write_reg(axis, 0x6C, chopconf);
}

static bool tmc_read_reg(uint8_t axis, uint8_t reg, uint32_t* out_val) {
    *out_val = 0;
#if STARDRIVE_TMC_SHARED_HW_UART
    if (axis >= STARDRIVE_AXIS_COUNT) return false;
    uint8_t req[4];
    req[0] = 0x05;
    req[1] = AXIS_TMC_ADDR[axis] & 0x03;
    req[2] = reg & 0x7F;
    req[3] = tmc_crc8(req, 3);

    while (Serial2.available() > 0) {
        (void)Serial2.read();
    }
    Serial2.write(req, 4);
    Serial2.flush();

    uint8_t rx[32];
    size_t n = 0;
    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < 25UL && n < sizeof(rx)) {
        while (Serial2.available() > 0 && n < sizeof(rx)) {
            rx[n++] = (uint8_t)Serial2.read();
        }
        if (n >= 8) {
            for (size_t i = 0; i + 8 <= n; ++i) {
                if (rx[i] == 0x05 && rx[i + 1] == 0xFF && rx[i + 2] == (reg & 0x7F)) {
                    if (tmc_crc8(&rx[i], 7) == rx[i + 7]) {
                        *out_val = ((uint32_t)rx[i + 3] << 24)
                                 | ((uint32_t)rx[i + 4] << 16)
                                 | ((uint32_t)rx[i + 5] << 8)
                                 | ((uint32_t)rx[i + 6]);
                        return true;
                    }
                }
            }
        }
        delayMicroseconds(200);
    }
    return false;
#else
    (void)axis;
    (void)reg;
    return false;
#endif
}

// Poll TMC2209 DRV_STATUS (0x6F) & GSTAT (0x01) -> SD_FAULT_* bitmask
static uint8_t tmc_poll_health(uint8_t enable_mask, const volatile int64_t* vel_q16_arr) {
    (void)vel_q16_arr;
    uint8_t flags = 0;
#if STARDRIVE_TMC_SHARED_HW_UART
    for (uint8_t ax = 0; ax < 2 && ax < STARDRIVE_AXIS_COUNT; ++ax) {
        bool en = (enable_mask & (1U << ax)) != 0;
        uint32_t drv = 0;
        if (tmc_read_reg(ax, 0x6F, &drv)) {
            if (drv & (1UL << 0)) flags |= SD_FAULT_OTPW;
            if (drv & (1UL << 1)) flags |= SD_FAULT_OT;
            if (drv & (0x0FUL << 2)) flags |= SD_FAULT_SHORT;
            bool stst = ((drv >> 31) & 1UL) != 0;
            if (en && !stst && (drv & (0x03UL << 6))) flags |= SD_FAULT_OPEN_LOAD;
        }
        uint32_t gstat = 0;
        if (tmc_read_reg(ax, 0x01, &gstat)) {
            if (gstat & 0x04UL) flags |= SD_FAULT_UV_CP;
        }
    }
#else
    (void)enable_mask;
#endif
    return flags;
}

#endif
