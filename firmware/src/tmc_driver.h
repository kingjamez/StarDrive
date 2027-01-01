#pragma once
#include <Arduino.h>
#include "board_config.h"

// Zero-dependency TMC2209 Single-Wire UART Register Configurator.
// Supports both BTT E3 RRF (per-axis single-wire GPIO UART) and FYSETC E4 (shared Serial2 UART).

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

static uint8_t tmc2209_microsteps_to_mres(uint16_t usteps) {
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

static uint8_t tmc2209_ma_to_cs(uint16_t ma, bool vsense) {
    // I_rms = ((CS + 1) / 32) * (V_fs / (R_sense + 0.02)) * (1 / sqrt(2))
    float vfs = vsense ? 0.180f : 0.325f;
    float cs_f = ((float)ma / 1000.0f) * 1.41421356f * (STARDRIVE_TMC_RSENSE_OHM + 0.02f) * 32.0f / vfs - 1.0f;
    int cs = (int)(cs_f + 0.5f);
    if (cs < 0) cs = 0;
    if (cs > 31) cs = 31;
    return (uint8_t)cs;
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
    uint8_t irun = tmc2209_ma_to_cs(run_ma, vsense);
    uint8_t ihold = tmc2209_ma_to_cs(hold_ma, vsense);
    uint8_t mres = tmc2209_microsteps_to_mres(microsteps);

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
