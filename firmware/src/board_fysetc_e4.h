#pragma once
#include <Arduino.h>

// Verified FYSETC E4 v1.0 pinout (ESP32, 240 MHz, 4x onboard TMC2209 on shared UART2 + Wi-Fi)
// Note FYSETC E4's non-sequential TMC2209 UART addresses: X=1, Y=3, Z=0, E=2!

#define STARDRIVE_BOARD_ID      2
#define STARDRIVE_BOARD_NAME    "FYSETC E4 v1.0"
#define STARDRIVE_AXIS_COUNT    4
#define STARDRIVE_ISR_TICK_HZ   50000UL

static const uint8_t AXIS_STEP_PIN[4]    = { 27, 33, 14, 16 };
static const uint8_t AXIS_DIR_PIN[4]     = { 26, 32, 12, 17 };
static const uint8_t AXIS_EN_PIN[4]      = { 25, 25, 25, 25 }; // Shared active LOW enable on GPIO 25
static const uint8_t AXIS_TMC_ADDR[4]    = { 1,  3,  0,  2  }; // X=1, Y=3, Z=0, E=2
static const int8_t  AXIS_ENDSTOP_PIN[4] = { 34, 35, 15, -1 };

#define STARDRIVE_TMC_SHARED_HW_UART 1
#define STARDRIVE_TMC_UART_TX_PIN    22
#define STARDRIVE_TMC_UART_RX_PIN    21
#define STARDRIVE_TMC_RSENSE_OHM     0.11f

// Default SoftAP Wi-Fi credentials for Pi-free iPhone travel mode (UDP port 4040)
#define STARDRIVE_WIFI_AP_SSID       "StarDrive-E4"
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
