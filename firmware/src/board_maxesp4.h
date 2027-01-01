#pragma once
#include <Arduino.h>

// Verified OnStep MaxESP4 (standard PCB, ESP32S) pinout — extracted verbatim from
// official OnStepX `src/pinmaps/Pins.MaxESP4.h`!
//
// Axis 0 (Az/RA):       STEP=18, DIR=0,  EN=5 (shared), TMC2209 UART Addr=0, HOME=14
// Axis 1 (Alt/Dec):     STEP=27, DIR=26, EN=5 (shared), TMC2209 UART Addr=1, HOME=13
// Axis 2 (Rotator):     STEP=2,  DIR=15, EN=5 (shared), TMC2209 UART Addr=2
// Axis 3 (Focuser):     STEP=19, DIR=15, EN=5 (shared), TMC2209 UART Addr=3
// Note: Axis 2 & Axis 3 share DIR pin GPIO 15 — handled cleanly via per-axis DIR->STEP pulsing!
// TMC2209 Shared UART:  TX=GPIO 4, RX=GPIO 39 (input-only VN)

#define STARDRIVE_BOARD_ID      5
#define STARDRIVE_BOARD_NAME    "OnStep MaxESP4 (ESP32)"
#define STARDRIVE_AXIS_COUNT    4
#define STARDRIVE_ISR_TICK_HZ   50000UL
#define STARDRIVE_SHARED_DIR    1

static const uint8_t AXIS_STEP_PIN[4]    = { 18, 27, 2,  19 };
static const uint8_t AXIS_DIR_PIN[4]     = { 0,  26, 15, 15 };
static const uint8_t AXIS_EN_PIN[4]      = { 5,  5,  5,  5  }; // Shared active LOW enable on GPIO 5
static const uint8_t AXIS_TMC_ADDR[4]    = { 0,  1,  2,  3  };
static const int8_t  AXIS_ENDSTOP_PIN[4] = { 14, 13, 23, -1 }; // Home1=14, Home2=13, Limit=23

#define STARDRIVE_TMC_SHARED_HW_UART 1
#define STARDRIVE_TMC_UART_TX_PIN    4
#define STARDRIVE_TMC_UART_RX_PIN    39
#define STARDRIVE_TMC_RSENSE_OHM     0.11f

// Native ESP32 Wi-Fi SoftAP for Pi-free iPhone StarTrack travel mode (UDP port 4040)
#define STARDRIVE_WIFI_AP_SSID       "StarDrive-MaxESP4"
#define STARDRIVE_WIFI_AP_PASS       "stardrive"
#define STARDRIVE_UDP_PORT           4040

static inline void IRAM_ATTR board_fast_step_high(uint8_t axis) {
    uint8_t pin = AXIS_STEP_PIN[axis];
    if (pin < 32) { GPIO.out_w1ts = (1UL << pin); }
    else { GPIO.out1_w1ts.val = (1UL << (pin - 32)); }
}

static inline void IRAM_ATTR board_fast_step_low(uint8_t axis) {
    uint8_t pin = AXIS_STEP_PIN[axis];
    if (pin < 32) { GPIO.out_w1tc = (1UL << pin); }
    else { GPIO.out1_w1tc.val = (1UL << (pin - 32)); }
}

static inline void IRAM_ATTR board_fast_dir_write(uint8_t axis, bool high) {
    uint8_t pin = AXIS_DIR_PIN[axis];
    if (high) {
        if (pin < 32) { GPIO.out_w1ts = (1UL << pin); }
        else { GPIO.out1_w1ts.val = (1UL << (pin - 32)); }
    } else {
        if (pin < 32) { GPIO.out_w1tc = (1UL << pin); }
        else { GPIO.out1_w1tc.val = (1UL << (pin - 32)); }
    }
}
