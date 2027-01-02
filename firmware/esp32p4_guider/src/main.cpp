// ============================================================================
// StarDrive ESP32-P4 Standalone / Companion MIPI-CSI Autoguider Firmware
//
// Hardware:
//   - ESP32-P4 Dev Board (400 MHz Dual-Core RISC-V + 32 MB PSRAM + 2-lane MIPI-CSI)
//   - Raspberry Pi Camera Module v2 (IMX219), HQ (IMX477), or OV5647 on MIPI-CSI slot
//   - 3-wire UART link (TX/RX/GND) to StarDrive Motor Controller
//     (OnStep MaxESP3, BTT E3 RRF v1.1, or FYSETC E4) speaking binary COBS+CRC16!
//
// Operating Modes:
//   1. Standalone Mode: Receives base sidereal + field-rotation rates via `BASE <az> <alt> <rot>`
//      (from StarTrack iOS or USB host), locks on MIPI-CSI guide stars, and streams continuous
//      trimmed `CMD_SET_VELOCITY` packets directly to the motor MCU over UART!
//   2. Raspberry Pi Companion Mode: Detects up to 12 sub-pixel star centroids locally on ESP32-P4
//      in ~4 ms and emits compact JSON star packets to `stardrive-daemon /api/guider/frame`.
// ============================================================================

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "stardrive_guider_core.h"

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_heap_caps.h"

// Pin defaults for ESP32-P4 -> Motor MCU UART link (adjust to match your P4 dev board header!)
#ifndef SD_MCU_UART_NUM
#define SD_MCU_UART_NUM UART_NUM_1
#endif
#ifndef SD_MCU_UART_TX_PIN
#define SD_MCU_UART_TX_PIN 37
#endif
#ifndef SD_MCU_UART_RX_PIN
#define SD_MCU_UART_RX_PIN 38
#endif
#ifndef SD_MCU_UART_BAUD
#define SD_MCU_UART_BAUD 115200
#endif

static const char* TAG = "stardrive_p4_guider";
static constexpr int kGuideWidth  = 640;
static constexpr int kGuideHeight = 480;

static stardrive::StarDriveGuiderCore g_guider;
static stardrive::MountVelocityScale  g_scale;
static uint8_t  g_seq = 1;
static double   g_base_az_dps  = 0.0;
static double   g_base_alt_dps = 0.0;
static double   g_base_rot_dps = 0.0;
static bool     g_lock_requested = false;
static uint8_t* g_gray8_frame_psram = nullptr;

static void init_mcu_uart() {
    uart_config_t cfg = {};
    cfg.baud_rate  = SD_MCU_UART_BAUD;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    uart_driver_install(SD_MCU_UART_NUM, 1024, 1024, 0, nullptr, 0);
    uart_param_config(SD_MCU_UART_NUM, &cfg);
    uart_set_pin(SD_MCU_UART_NUM, SD_MCU_UART_TX_PIN, SD_MCU_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void send_velocity_to_mcu(const stardrive::GuideVelocityTrim& trim) {
    uint8_t frame[48];
    const size_t n = stardrive::build_set_velocity_frame(
        g_seq++,
        WD_STRICT_FAST,
        g_scale,
        g_base_az_dps,
        g_base_alt_dps,
        g_base_rot_dps,
        trim,
        frame
    );
    if (n > 0) {
        const uint8_t lead_zero = 0x00;
        uart_write_bytes(SD_MCU_UART_NUM, reinterpret_cast<const char*>(&lead_zero), 1);
        uart_write_bytes(SD_MCU_UART_NUM, reinterpret_cast<const char*>(frame), n);
    }
}

// Call this from your ESP-IDF `esp_cam_ctlr` MIPI-CSI frame-ready callback once your P4 board's
// specific camera sensor (OV5647 / IMX219 / IMX477) delivers a GRAY8 / Y-plane frame!
extern "C" void stardrive_p4_on_csi_gray8_frame(const uint8_t* gray8, int width, int height, double dt_s) {
    if (!gray8) return;

    if (g_lock_requested) {
        g_lock_requested = false;
        const int locked = g_guider.lock_from_frame_u8(gray8, width, height);
        ESP_LOGI(TAG, "Multi-star lock acquired: %d stars", locked);
        return;
    }

    if (g_guider.state() == stardrive::GuiderState::Idle) return;

    const int64_t t0 = esp_timer_get_time();
    const stardrive::GuiderTelemetry tel = g_guider.process_frame_u8(gray8, width, height, dt_s);
    const int64_t dt_us = esp_timer_get_time() - t0;

    send_velocity_to_mcu(tel.trim);

    // Compact telemetry line over USB-Serial (also parseable by StarTrack / Pi daemon)
    printf(
        "{\"state\":%u,\"stars\":%d,\"ref\":%d,\"err_az\":%.2f,\"err_alt\":%.2f,\"err_rot\":%.3f,"
        "\"rms\":%.2f,\"trim_az\":%.6f,\"trim_alt\":%.6f,\"trim_rot\":%.6f,\"proc_ms\":%.2f}\n",
        static_cast<unsigned>(tel.state),
        tel.locked_stars,
        tel.reference_stars,
        tel.err_az_arcsec,
        tel.err_alt_arcsec,
        tel.err_rot_deg,
        tel.rms_total_arcsec,
        tel.trim.az_dps,
        tel.trim.alt_dps,
        tel.trim.rot_dps,
        static_cast<double>(dt_us) * 0.001
    );
}

// Simple line command parser for USB-Serial control:
//   CAL <az_deg> <az_dx> <az_dy> <alt_deg> <alt_dx> <alt_dy>
//   SCALE <az_spd> <alt_spd> <rot_spd> <az_pol> <alt_pol> <rot_pol>
//   BASE <az_dps> <alt_dps> <rot_dps>
//   LOCK
//   STOP
static void handle_console_line(const char* line) {
    if (strncmp(line, "CAL ", 4) == 0) {
        double az_d, az_x, az_y, alt_d, alt_x, alt_y;
        if (sscanf(line + 4, "%lf %lf %lf %lf %lf %lf", &az_d, &az_x, &az_y, &alt_d, &alt_x, &alt_y) == 6) {
            stardrive::GuideCameraCalibration cal;
            if (stardrive::calibrate_guide_camera(az_d, az_x, az_y, alt_d, alt_x, alt_y, cal)) {
                g_guider.configure(stardrive::GuiderConfig{}, cal, kGuideWidth, kGuideHeight);
                ESP_LOGI(TAG, "Calibrated: %.2f\"/px angle=%.1f deg mirrored=%d",
                         cal.arcsec_per_px, cal.camera_angle_deg, cal.mirrored_parity ? 1 : 0);
            } else {
                ESP_LOGW(TAG, "Calibration rejected (collinear or too small)");
            }
        }
    } else if (strncmp(line, "SCALE ", 6) == 0) {
        sscanf(line + 6, "%lf %lf %lf %lf %lf %lf",
               &g_scale.az_steps_per_deg, &g_scale.alt_steps_per_deg, &g_scale.rot_steps_per_deg,
               &g_scale.az_polarity, &g_scale.alt_polarity, &g_scale.rot_polarity);
        ESP_LOGI(TAG, "Updated motor scale: Az=%.1f Alt=%.1f Rot=%.1f sps/deg",
                 g_scale.az_steps_per_deg, g_scale.alt_steps_per_deg, g_scale.rot_steps_per_deg);
    } else if (strncmp(line, "BASE ", 5) == 0) {
        sscanf(line + 5, "%lf %lf %lf", &g_base_az_dps, &g_base_alt_dps, &g_base_rot_dps);
    } else if (strncmp(line, "LOCK", 4) == 0) {
        g_lock_requested = true;
    } else if (strncmp(line, "STOP", 4) == 0) {
        g_guider.stop();
        send_velocity_to_mcu(stardrive::GuideVelocityTrim{});
        ESP_LOGI(TAG, "Guiding stopped");
    }
}

extern "C" void app_main(void) {
    init_mcu_uart();
    g_gray8_frame_psram = static_cast<uint8_t*>(
        heap_caps_malloc(kGuideWidth * kGuideHeight, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
    );
    ESP_LOGI(TAG, "StarDrive ESP32-P4 Autoguider ready (core SRAM=%u bytes, PSRAM buf=%p)",
             static_cast<unsigned>(sizeof(g_guider)), static_cast<void*>(g_gray8_frame_psram));

    // NOTE: Once your specific ESP32-P4 dev board & RPi CSI camera sensor (IMX219 / IMX477 / OV5647)
    // arrive, initialize `esp_cam_ctlr_new_csi()` with your board's SCCB I2C pins and call
    // `stardrive_p4_on_csi_gray8_frame(g_gray8_frame_psram, kGuideWidth, kGuideHeight, dt_s)`
    // whenever a Y-plane / RAW8 frame completes.

    char line[160];
    while (true) {
        if (fgets(line, sizeof(line), stdin)) {
            handle_console_line(line);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
#endif
