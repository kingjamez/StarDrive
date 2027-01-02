#pragma once
#include <Arduino.h>

// Verified OnStep MaxESP3 (v3.x, ESP32S + TMC2130/TMC5160 SPI) pinout — cross-verified
// against both official OnStepX `Pins.MaxESP3.h` AND live MaxESP3 OnStep 4.24 firmware dump!
//
// Axis 0 (Az/RA):    STEP=18, DIR=0,  EN=12 (shared), SPI CS=23
// Axis 1 (Alt/Dec):  STEP=27, DIR=26, EN=12 (shared), SPI CS=5
// Axis 2 (Rotator):  STEP=2,  DIR=15, EN=12 (shared)
// Axis 3 (Focuser):  STEP=19, DIR=15, EN=12 (shared)
// Shared TMC SPI:    MOSI=13, SCK=14, MISO=4 (40-bit SPI Mode 3)
// Home/Limit:        Home1=21, Home2=22, Limit=39

#define STARDRIVE_BOARD_ID      6
#define STARDRIVE_BOARD_NAME    "OnStep MaxESP3 (ESP32 + TMC SPI)"
#define STARDRIVE_AXIS_COUNT    4
#define STARDRIVE_ISR_TICK_HZ   50000UL
#define STARDRIVE_SHARED_DIR    1

static const uint8_t DRAM_ATTR AXIS_STEP_PIN[4] = { 18, 27, 2,  19 };
static const uint8_t DRAM_ATTR AXIS_DIR_PIN[4]  = { 0,  26, 15, 15 };
static const uint8_t AXIS_EN_PIN[4]      = { 12, 12, 12, 12 }; // Shared active LOW enable on GPIO 12
static const int8_t  AXIS_TMC_CS_PIN[4]  = { 23, 5,  -1, -1 }; // SPI CS: Axis0=23, Axis1=5
static const int8_t  AXIS_ENDSTOP_PIN[4] = { 21, 22, 39, -1 }; // Home1=21, Home2=22, Shared Limit=39

#define STARDRIVE_TMC_SPI            1
#define STARDRIVE_TMC_SPI_MOSI_PIN   13
#define STARDRIVE_TMC_SPI_SCK_PIN    14
#define STARDRIVE_TMC_SPI_MISO_PIN   4
#define STARDRIVE_TMC_RSENSE_OHM     0.11f

// Native ESP32 Wi-Fi SoftAP (fallback when away from home Wi-Fi) & mDNS hostname
#define STARDRIVE_WIFI_AP_SSID       "StarDrive-MaxESP3"
#define STARDRIVE_WIFI_AP_PASS       "stardrive"
#define STARDRIVE_MDNS_HOST          "stardrive"
#define STARDRIVE_UDP_PORT           4040

// MaxESP3 Wemos D1 Mini (SWS) socket uses ESP32 Serial2 (RX=16, TX=17) — ready for future Wi-Fi offload!
#define STARDRIVE_AUX_SERIAL_BRIDGE  1
#define STARDRIVE_AUX_SERIAL_RX_PIN  16
#define STARDRIVE_AUX_SERIAL_TX_PIN  17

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
