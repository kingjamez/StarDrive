#pragma once
#include <Arduino.h>

// Verified BigTreeTech E3 RRF v1.1 pinout (STM32F407VGT6, 168 MHz, 4x onboard TMC2209 UART)
// Source: Official BigTreeTech E3 RRF v1.1 schematic & Klipper generic-bigtreetech-e3-rrf-v1.1.cfg

#define STARDRIVE_BOARD_ID      1
#define STARDRIVE_BOARD_NAME    "BTT E3 RRF v1.1"
#define STARDRIVE_AXIS_COUNT    4
#define STARDRIVE_ISR_TICK_HZ   50000UL

// Axis 0: Azimuth (X), Axis 1: Altitude (Y), Axis 2: Derotator (Z), Axis 3: Focuser (E0)
static const uint32_t AXIS_STEP_PIN[4]    = { PD5,  PD0,  PC6,  PD12 };
static const uint32_t AXIS_DIR_PIN[4]     = { PD4,  PA15, PC7,  PD13 };
static const uint32_t AXIS_EN_PIN[4]      = { PD7,  PD3,  PD14, PD10 }; // Active LOW
static const uint32_t AXIS_UART_PIN[4]    = { PD6,  PD1,  PD15, PD11 }; // Single-wire TMC2209 UART
static const uint8_t  AXIS_TMC_ADDR[4]    = { 0,    0,    0,    0    }; // Individual pins -> addr 0
static const int32_t  AXIS_ENDSTOP_PIN[4] = { PC0,  PC1,  PC2,  -1   };

#define STARDRIVE_TMC_SHARED_HW_UART 0
#define STARDRIVE_TMC_RSENSE_OHM     0.11f

static inline void board_fast_step_high(uint8_t axis) {
    digitalWriteFast(digitalPinToPinName(AXIS_STEP_PIN[axis]), HIGH);
}

static inline void board_fast_step_low(uint8_t axis) {
    digitalWriteFast(digitalPinToPinName(AXIS_STEP_PIN[axis]), LOW);
}

static inline void board_fast_dir_write(uint8_t axis, bool high) {
    digitalWriteFast(digitalPinToPinName(AXIS_DIR_PIN[axis]), high ? HIGH : LOW);
}
