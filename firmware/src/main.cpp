#include <Arduino.h>
#include "board_config.h"
#include "protocol.h"
#include "stepper_engine.h"
#include "tmc_driver.h"

#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
  #include <WiFi.h>
  #include <WiFiUdp.h>
  #include <ESPmDNS.h>
  #include <Preferences.h>
  static WiFiUDP     g_udp;
  static Preferences g_prefs;
  static bool        g_wifi_is_sta = false;
  static bool        g_wifi_reconfig_pending = false;
  static uint32_t    g_wifi_reconfig_at_ms = 0;
  static String      g_wifi_sta_ssid;
  static String      g_wifi_sta_pass;
#endif

#if defined(ESP32) && defined(STARDRIVE_ENABLE_OTA) && STARDRIVE_ENABLE_OTA
  #include <ArduinoOTA.h>
  #include <WebServer.h>
  #include <Update.h>
  static WebServer g_web(80);
  static bool      g_ota_active = false;
#endif

#if defined(ESP32) && defined(STARDRIVE_ENABLE_BLE) && STARDRIVE_ENABLE_BLE
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLEUtils.h>
  #include <BLE2902.h>

  // Nordic UART Service (NUS) UUIDs for universal iOS CoreBluetooth / nRF Connect compatibility
  static const char* SD_BLE_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
  static const char* SD_BLE_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
  static const char* SD_BLE_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

  static BLEServer*         g_ble_server = nullptr;
  static BLECharacteristic* g_ble_tx_char = nullptr;
  static volatile bool      g_ble_connected = false;
  static volatile bool      g_ble_needs_restart_adv = false;

  // Lock-free 8-slot SPSC ring buffer: Core 0 (BLE onWrite) -> Core 1 (loop)
  static const uint8_t      SD_BLE_Q_SLOTS = 8;
  static uint8_t            g_ble_q_buf[SD_BLE_Q_SLOTS][160];
  static uint16_t           g_ble_q_len[SD_BLE_Q_SLOTS];
  static volatile uint8_t   g_ble_q_head = 0;
  static volatile uint8_t   g_ble_q_tail = 0;

  class StarDriveBleServerCallbacks : public BLEServerCallbacks {
      void onConnect(BLEServer* /*pServer*/) override {
          g_ble_connected = true;
      }
      void onDisconnect(BLEServer* /*pServer*/) override {
          g_ble_connected = false;
          g_ble_needs_restart_adv = true;
      }
  };

  class StarDriveBleRxCallbacks : public BLECharacteristicCallbacks {
      void onWrite(BLECharacteristic* pCharacteristic) override {
          std::string val = pCharacteristic->getValue();
          if (val.empty() || val.size() > 160) return;
          uint8_t head = g_ble_q_head;
          uint8_t next = (uint8_t)((head + 1) % SD_BLE_Q_SLOTS);
          if (next == g_ble_q_tail) return; // queue full
          memcpy(g_ble_q_buf[head], val.data(), val.size());
          g_ble_q_len[head] = (uint16_t)val.size();
          g_ble_q_head = next;
      }
  };

  static StarDriveBleServerCallbacks g_ble_server_cb;
  static StarDriveBleRxCallbacks     g_ble_rx_cb;

  static void sd_ble_init() {
      BLEDevice::init(STARDRIVE_WIFI_AP_SSID);
      BLEDevice::setMTU(185);
      g_ble_server = BLEDevice::createServer();
      g_ble_server->setCallbacks(&g_ble_server_cb);

      BLEService* service = g_ble_server->createService(SD_BLE_SERVICE_UUID);

      g_ble_tx_char = service->createCharacteristic(
          SD_BLE_TX_CHAR_UUID,
          BLECharacteristic::PROPERTY_NOTIFY
      );
      g_ble_tx_char->addDescriptor(new BLE2902());

      BLECharacteristic* rx_char = service->createCharacteristic(
          SD_BLE_RX_CHAR_UUID,
          BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
      );
      rx_char->setCallbacks(&g_ble_rx_cb);

      service->start();

      BLEAdvertising* adv = BLEDevice::getAdvertising();
      adv->addServiceUUID(SD_BLE_SERVICE_UUID);
      adv->setScanResponse(true);
      adv->setMinPreferred(0x06);
      adv->setMaxPreferred(0x12);
      BLEDevice::startAdvertising();
  }
#endif

#ifndef STARDRIVE_MDNS_HOST
  #define STARDRIVE_MDNS_HOST "stardrive"
#endif

static StepperEngine g_engine;
static uint8_t  g_serial_rx[160];
static size_t   g_serial_rx_len = 0;
#if defined(ESP32) && defined(STARDRIVE_AUX_SERIAL_BRIDGE) && STARDRIVE_AUX_SERIAL_BRIDGE
static uint8_t  g_aux_rx[160];
static size_t   g_aux_rx_len = 0;
#endif
static uint32_t g_last_1khz_us = 0;
static uint32_t g_last_health_ms = 0;

#if defined(STM32F4xx)
  static HardwareTimer* g_step_timer = nullptr;
  static void on_step_timer_isr() {
      g_engine.isr_tick_50khz();
  }
#elif defined(ESP32)
  static hw_timer_t* g_step_timer = nullptr;
  static void IRAM_ATTR on_step_timer_isr() {
      g_engine.isr_tick_50khz();
  }
#endif

// Halt motors & stop 50 kHz timer safely before OTA flash writes!
static void sd_prepare_for_ota() {
    g_engine.stop(true);
    g_engine.set_enable_mask(0);
#if defined(ESP32)
    if (g_step_timer) {
        timerAlarmDisable(g_step_timer);
    }
#endif
}

#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
static void sd_start_wifi() {
    WiFi.disconnect(true, false);
    delay(50);

    g_wifi_is_sta = false;
    if (g_wifi_sta_ssid.length() > 0) {
        WiFi.mode(WIFI_STA);
        WiFi.setHostname(STARDRIVE_MDNS_HOST);
        WiFi.begin(g_wifi_sta_ssid.c_str(), g_wifi_sta_pass.c_str());
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && (uint32_t)(millis() - t0) < 8000UL) {
            delay(200);
        }
        if (WiFi.status() == WL_CONNECTED) {
            g_wifi_is_sta = true;
        }
    }

    if (!g_wifi_is_sta) {
        // Automatic dark-sky field SoftAP fallback when home Wi-Fi isn't reachable
        WiFi.mode(WIFI_AP);
        WiFi.softAP(STARDRIVE_WIFI_AP_SSID, STARDRIVE_WIFI_AP_PASS);
    }

    MDNS.end();
    if (MDNS.begin(STARDRIVE_MDNS_HOST)) {
        MDNS.addService("stardrive", "udp", STARDRIVE_UDP_PORT);
        MDNS.addService("http", "tcp", 80);
    }
    g_udp.stop();
    g_udp.begin(STARDRIVE_UDP_PORT);
}
#endif

#if defined(ESP32) && defined(STARDRIVE_ENABLE_OTA) && STARDRIVE_ENABLE_OTA
static void sd_ota_web_init() {
    ArduinoOTA.setHostname(STARDRIVE_MDNS_HOST);
    ArduinoOTA.setPassword("stardrive");
    ArduinoOTA.onStart([]() {
        g_ota_active = true;
        sd_prepare_for_ota();
    });
    ArduinoOTA.onEnd([]() {
        g_ota_active = false;
    });
    ArduinoOTA.onError([](ota_error_t /*err*/) {
        g_ota_active = false;
        if (g_step_timer) timerAlarmEnable(g_step_timer);
    });
    ArduinoOTA.begin();

    // Browser status, Wi-Fi STA config, and 1-click OTA firmware upload page (http://stardrive.local/ or 192.168.4.1)
    g_web.on("/", HTTP_GET, []() {
        String ip = g_wifi_is_sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
        String mode = g_wifi_is_sta ? ("Home Wi-Fi STA (" + g_wifi_sta_ssid + ")") : ("Field SoftAP (" + String(STARDRIVE_WIFI_AP_SSID) + ")");
        String html = F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                        "<title>StarDrive MCU</title><style>body{font-family:-apple-system,sans-serif;background:#0c111d;color:#e8f0ff;padding:18px;max-width:520px;margin:auto}"
                        ".card{background:#162033;border:1px solid #2c3f63;border-radius:12px;padding:14px;margin:12px 0}"
                        "input,button{width:100%;padding:10px;margin:6px 0;border-radius:8px;border:1px solid #35507d;background:#0c111d;color:#fff;box-sizing:border-box}"
                        "button{background:#1e6fa8;border:none;font-weight:700}</style></head><body><h2>StarDrive MCU</h2><div class='card'>");
        html += "<b>Board:</b> " + String(STARDRIVE_BOARD_NAME) + "<br>";
        html += "<b>Firmware:</b> v" + String(SD_FW_MAJOR) + "." + String(SD_FW_MINOR) + " (" + String(STARDRIVE_ISR_TICK_HZ / 1000) + " kHz ISR)<br>";
        html += "<b>Wi-Fi:</b> " + mode + " &bull; " + ip + "<br>";
        html += "<b>BLE:</b> " + String(STARDRIVE_WIFI_AP_SSID) + "<br>";
        html += "<b>Motors EN:</b> 0x" + String(g_engine.enable_mask, HEX) + " &bull; <b>Faults:</b> 0x" + String(g_engine.fault_flags, HEX) + "<br>";
        html += "<b>Pos [Az,Alt,Rot,Foc]:</b> [" + String(g_engine.axes[0].pos_steps) + ", " + String(g_engine.axes[1].pos_steps)
              + ", " + String(g_engine.axes[2].pos_steps) + ", " + String(g_engine.axes[3].pos_steps) + "]";
        html += F("</div><div class='card'><h3>Wireless OTA Firmware Update</h3>"
                  "<form method='POST' action='/update' enctype='multipart/form-data'>"
                  "<input type='file' name='firmware' accept='.bin' required>"
                  "<button type='submit'>Upload &amp; Flash firmware.bin</button></form></div>"
                  "<div class='card'><h3>Home Wi-Fi (STA + Auto AP Fallback)</h3>"
                  "<form method='POST' action='/wifi'>"
                  "<input name='ssid' placeholder='Home Wi-Fi SSID (leave blank for AP only)'>"
                  "<input name='pass' type='password' placeholder='Wi-Fi Password'>"
                  "<button type='submit'>Save Wi-Fi &amp; Reconnect</button></form></div></body></html>");
        g_web.send(200, "text/html", html);
    });

    g_web.on("/wifi", HTTP_POST, []() {
        String ssid = g_web.arg("ssid");
        String pass = g_web.arg("pass");
        ssid.trim();
        g_wifi_sta_ssid = ssid;
        g_wifi_sta_pass = pass;
        g_prefs.begin("stardrive", false);
        g_prefs.putString("ssid", ssid);
        g_prefs.putString("pass", pass);
        g_prefs.end();
        g_wifi_reconfig_pending = true;
        g_wifi_reconfig_at_ms = millis() + 400UL;
        g_web.send(200, "text/plain", ssid.length() > 0 ? ("Saved SSID '" + ssid + "'. Reconnecting...") : "Cleared STA SSID. Switching to SoftAP...");
    });

    g_web.on(
        "/update",
        HTTP_POST,
        []() {
            bool ok = !Update.hasError();
            g_web.send(ok ? 200 : 500, "text/plain", ok ? "OTA Update OK! Rebooting StarDrive..." : "OTA Update FAILED!");
            delay(300);
            if (ok) ESP.restart();
            else if (g_step_timer) timerAlarmEnable(g_step_timer);
        },
        []() {
            HTTPUpload& up = g_web.upload();
            if (up.status == UPLOAD_FILE_START) {
                g_ota_active = true;
                sd_prepare_for_ota();
                Update.begin(UPDATE_SIZE_UNKNOWN);
            } else if (up.status == UPLOAD_FILE_WRITE) {
                Update.write(up.buf, up.currentSize);
            } else if (up.status == UPLOAD_FILE_END) {
                Update.end(true);
                g_ota_active = false;
            }
        }
    );

    g_web.begin();
}
#endif

static size_t handle_decoded_command(const uint8_t* payload, size_t len, uint8_t* rsp_payload) {
    if (len < 3 || payload[0] != SD_PROTO_VERSION) {
        rsp_payload[0] = SD_PROTO_VERSION;
        rsp_payload[1] = (len >= 2) ? payload[1] : 0;
        rsp_payload[2] = RSP_ERROR;
        rsp_payload[3] = 1;
        return 4;
    }

    uint8_t seq = payload[1];
    uint8_t cmd = payload[2];
    const uint8_t* body = payload + 3;
    size_t body_len = len - 3;

    g_engine.last_host_ms = millis();
    rsp_payload[0] = SD_PROTO_VERSION;
    rsp_payload[1] = seq;

    switch (cmd) {
        case CMD_PING: {
            rsp_payload[2] = RSP_PONG;
            sd_write_u16(rsp_payload + 3, STARDRIVE_BOARD_ID);
            rsp_payload[5] = SD_FW_MAJOR;
            rsp_payload[6] = SD_FW_MINOR;
            sd_write_u32(rsp_payload + 7, STARDRIVE_ISR_TICK_HZ);
            rsp_payload[11] = STARDRIVE_AXIS_COUNT;
            sd_write_u32(rsp_payload + 12, millis());
            return 16;
        }
        case CMD_ENABLE_AXES: {
            if (body_len < 1) break;
            g_engine.set_enable_mask(body[0]);
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_SET_VELOCITY: {
            if (body_len < 1 + 4 * SD_MAX_AXES) break;
            int32_t vels[SD_MAX_AXES];
            for (int i = 0; i < SD_MAX_AXES; ++i) {
                vels[i] = sd_read_i32(body + 1 + i * 4);
            }
            g_engine.set_velocity(body[0], vels);
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_MOVE_REL: {
            if (body_len < 1 + 4 * SD_MAX_AXES + 8) break;
            int32_t deltas[SD_MAX_AXES];
            for (int i = 0; i < SD_MAX_AXES; ++i) {
                deltas[i] = sd_read_i32(body + 1 + i * 4);
            }
            uint32_t mv = sd_read_u32(body + 1 + 4 * SD_MAX_AXES);
            uint32_t ma = sd_read_u32(body + 1 + 4 * SD_MAX_AXES + 4);
            g_engine.move_relative(body[0], deltas, mv, ma);
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_STOP: {
            bool hard = (body_len >= 1) && (body[0] != 0);
            g_engine.stop(hard);
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_SET_LIMITS: {
            if (body_len < 18) break;
            uint8_t ax = body[0];
            if (ax < STARDRIVE_AXIS_COUNT) {
                g_engine.axes[ax].max_vel_q16 = (int64_t)sd_read_u32(body + 1) * 65536LL;
                g_engine.axes[ax].max_accel_q16_per_ms = ((int64_t)sd_read_u32(body + 5) * 65536LL) / 1000LL;
                g_engine.axes[ax].soft_min_steps = sd_read_i32(body + 9);
                g_engine.axes[ax].soft_max_steps = sd_read_i32(body + 13);
                uint8_t flags = body[17];
                g_engine.axes[ax].invert_dir            = (flags & SD_LIM_INVERT_DIR) != 0;
                g_engine.axes[ax].use_soft_limits       = (flags & SD_LIM_USE_SOFT) != 0;
                g_engine.axes[ax].use_hard_limits       = (flags & SD_LIM_USE_HARD) != 0;
                g_engine.axes[ax].endstop_active_high   = (flags & SD_LIM_ENDSTOP_ACT_HI) != 0;
                g_engine.axes[ax].limit_block_pos_dir   = (flags & SD_LIM_BLOCK_POS_DIR) != 0;
                g_engine.axes[ax].limit_block_both_dirs = (flags & SD_LIM_BLOCK_BOTH_DIRS) != 0;
            }
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_CONFIG_TMC: {
            if (body_len < 8) break;
            tmc_configure_axis(
                body[0],
                sd_read_u16(body + 1),
                sd_read_u16(body + 3),
                sd_read_u16(body + 5),
                body[7] != 0
            );
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_GET_TELEMETRY: {
            rsp_payload[2] = RSP_TELEMETRY;
            rsp_payload[3] = g_engine.motion_state;
            rsp_payload[4] = g_engine.fault_flags | g_engine.limit_fault_flag;
            rsp_payload[5] = g_engine.read_endstop_mask();
            rsp_payload[6] = g_engine.enable_mask;
            sd_write_u32(rsp_payload + 7, millis());
            for (int i = 0; i < SD_MAX_AXES; ++i) {
                int32_t pos = (i < STARDRIVE_AXIS_COUNT) ? g_engine.axes[i].pos_steps : 0;
                sd_write_i32(rsp_payload + 11 + i * 4, pos);
            }
            for (int i = 0; i < SD_MAX_AXES; ++i) {
                int32_t vq = (i < STARDRIVE_AXIS_COUNT) ? (int32_t)g_engine.axes[i].vel_q16 : 0;
                sd_write_i32(rsp_payload + 11 + 4 * SD_MAX_AXES + i * 4, vq);
            }
            return 11 + 8 * SD_MAX_AXES;
        }
        case CMD_HEARTBEAT: {
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
        }
        case CMD_READ_TMC: {
            if (body_len < 2) break;
            uint8_t ax = body[0];
            uint8_t reg = body[1];
            uint32_t val = 0;
            bool ok = tmc_read_reg(ax, reg, &val);
            rsp_payload[2] = RSP_TMC_REG;
            rsp_payload[3] = ax;
            rsp_payload[4] = reg;
            rsp_payload[5] = ok ? 1 : 0;
            sd_write_u32(rsp_payload + 6, val);
            return 10;
        }
        case CMD_SET_WIFI: {
#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
            if (body_len < 2) break;
            uint8_t ssid_len = body[0];
            uint8_t pass_len = body[1];
            if (ssid_len > 32 || pass_len > 64 || body_len < (size_t)(2 + ssid_len + pass_len)) break;
            char sbuf[33];
            char pbuf[65];
            memcpy(sbuf, body + 2, ssid_len);
            sbuf[ssid_len] = '\0';
            memcpy(pbuf, body + 2 + ssid_len, pass_len);
            pbuf[pass_len] = '\0';
            g_wifi_sta_ssid = String(sbuf);
            g_wifi_sta_pass = String(pbuf);
            g_prefs.begin("stardrive", false);
            g_prefs.putString("ssid", g_wifi_sta_ssid);
            g_prefs.putString("pass", g_wifi_sta_pass);
            g_prefs.end();
            g_wifi_reconfig_pending = true;
            g_wifi_reconfig_at_ms = millis() + 300UL;
            rsp_payload[2] = RSP_ACK;
            rsp_payload[3] = cmd;
            return 4;
#else
            break;
#endif
        }
        default:
            break;
    }

    rsp_payload[2] = RSP_ERROR;
    rsp_payload[3] = 2;
    return 4;
}

static size_t process_wire_frame(const uint8_t* frame, size_t len, uint8_t* tx_out) {
    uint8_t decoded[128];
    int payload_len = sd_deframe_packet(frame, len, decoded, sizeof(decoded));
    if (payload_len < 0) {
        return 0;
    }
    uint8_t rsp_payload[96];
    size_t rsp_len = handle_decoded_command(decoded, (size_t)payload_len, rsp_payload);
    return sd_frame_packet(rsp_payload, rsp_len, tx_out);
}

void setup() {
    Serial.begin(115200);
#if defined(ESP32) && defined(STARDRIVE_AUX_SERIAL_BRIDGE) && STARDRIVE_AUX_SERIAL_BRIDGE
    Serial2.begin(115200, SERIAL_8N1, STARDRIVE_AUX_SERIAL_RX_PIN, STARDRIVE_AUX_SERIAL_TX_PIN);
#endif
    g_engine.init();
    tmc_init_bus();

    // Configure safe default TMC parameters on all axes (800mA run, 350mA hold, 16x w/ 256x intpol stealthChop)
    for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
        tmc_configure_axis(i, 800, 350, 16, true);
    }

    // Start deterministic 50 kHz hardware timer ISR
#if defined(STM32F4xx)
    g_step_timer = new HardwareTimer(TIM2);
    g_step_timer->setOverflow(STARDRIVE_ISR_TICK_HZ, HERTZ_FORMAT);
    g_step_timer->attachInterrupt(on_step_timer_isr);
    g_step_timer->resume();
#elif defined(ESP32)
    g_step_timer = timerBegin(0, 80, true); // 1 MHz tick
    timerAttachInterrupt(g_step_timer, &on_step_timer_isr, true);
    timerAlarmWrite(g_step_timer, 1000000UL / STARDRIVE_ISR_TICK_HZ, true); // 20 us = 50 kHz
    timerAlarmEnable(g_step_timer);
#endif

    // Optional Home Wi-Fi STA (from NVS) with automatic Field SoftAP fallback + mDNS + UDP + OTA
#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
    g_prefs.begin("stardrive", true);
    g_wifi_sta_ssid = g_prefs.getString("ssid", "");
    g_wifi_sta_pass = g_prefs.getString("pass", "");
    g_prefs.end();
    sd_start_wifi();
#endif

#if defined(ESP32) && defined(STARDRIVE_ENABLE_OTA) && STARDRIVE_ENABLE_OTA
    sd_ota_web_init();
#endif

    // Native ESP32 BLE GATT UART transport (primary Pi-free iPhone CoreBluetooth link!)
#if defined(ESP32) && defined(STARDRIVE_ENABLE_BLE) && STARDRIVE_ENABLE_BLE
    sd_ble_init();
#endif

    g_last_1khz_us = micros();
    g_last_health_ms = millis();
}

void loop() {
#if defined(ESP32) && defined(STARDRIVE_ENABLE_OTA) && STARDRIVE_ENABLE_OTA
    ArduinoOTA.handle();
    g_web.handleClient();
    if (g_ota_active) {
        return; // Keep main loop dedicated to OTA flash writes while motors are safely disabled
    }
#endif

#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
    if (g_wifi_reconfig_pending && (int32_t)(millis() - g_wifi_reconfig_at_ms) >= 0) {
        g_wifi_reconfig_pending = false;
        sd_start_wifi();
    }
#endif

    // 1. Run 1 kHz jerk-limited S-curve acceleration ramp + watchdog enforcement
    uint32_t now_us = micros();
    if ((uint32_t)(now_us - g_last_1khz_us) >= 1000UL) {
        g_last_1khz_us = now_us;
        g_engine.tick_1khz();
    }

    // 2. Background 2 Hz TMC5160 / TMC2209 health & StallGuard polling
    uint32_t now_ms = millis();
    if ((uint32_t)(now_ms - g_last_health_ms) >= 500UL) {
        g_last_health_ms = now_ms;
        volatile int64_t vels[SD_MAX_AXES] = {0, 0, 0, 0};
        for (uint8_t i = 0; i < STARDRIVE_AXIS_COUNT; ++i) {
            vels[i] = g_engine.axes[i].vel_q16;
        }
        uint8_t faults = tmc_poll_health(g_engine.enable_mask, vels);
        g_engine.fault_flags = faults;
        // Auto-stop immediately on thermal shutdown or coil short circuit!
        if ((faults & (SD_FAULT_OT | SD_FAULT_SHORT)) != 0 && g_engine.enable_mask != 0) {
            g_engine.stop(true);
            g_engine.set_enable_mask(0);
            g_engine.motion_state = STATE_FAULT;
        }
    }

    // 3. Service USB-Serial COBS frames
    while (Serial.available() > 0) {
        uint8_t b = (uint8_t)Serial.read();
        if (b == 0x00) {
            if (g_serial_rx_len > 0) {
                uint8_t tx[160];
                size_t tx_len = process_wire_frame(g_serial_rx, g_serial_rx_len, tx);
                if (tx_len > 0) {
                    Serial.write(tx, tx_len);
                }
                g_serial_rx_len = 0;
            }
        } else if (g_serial_rx_len < sizeof(g_serial_rx)) {
            g_serial_rx[g_serial_rx_len++] = b;
        } else {
            g_serial_rx_len = 0;
        }
    }

    // 3b. Service optional Wemos D1 Mini Serial2 COBS bridge (MaxESP3 GPIO 16/17)
#if defined(ESP32) && defined(STARDRIVE_AUX_SERIAL_BRIDGE) && STARDRIVE_AUX_SERIAL_BRIDGE
    while (Serial2.available() > 0) {
        uint8_t b = (uint8_t)Serial2.read();
        if (b == 0x00) {
            if (g_aux_rx_len > 0) {
                uint8_t tx[160];
                size_t tx_len = process_wire_frame(g_aux_rx, g_aux_rx_len, tx);
                if (tx_len > 0) {
                    Serial2.write(tx, tx_len);
                }
                g_aux_rx_len = 0;
            }
        } else if (g_aux_rx_len < sizeof(g_aux_rx)) {
            g_aux_rx[g_aux_rx_len++] = b;
        } else {
            g_aux_rx_len = 0;
        }
    }
#endif

    // 4. Service ESP32 Wi-Fi UDP frames (Home STA or Field SoftAP backup)
#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
    int pkt_len = g_udp.parsePacket();
    if (pkt_len > 0 && pkt_len <= 160) {
        uint8_t rx[160];
        int n = g_udp.read(rx, sizeof(rx));
        if (n > 0) {
            uint8_t tx[160];
            size_t tx_len = process_wire_frame(rx, (size_t)n, tx);
            if (tx_len > 0) {
                g_udp.beginPacket(g_udp.remoteIP(), g_udp.remotePort());
                g_udp.write(tx, tx_len);
                g_udp.endPacket();
            }
        }
    }
#endif

    // 5. Service ESP32 BLE GATT frames (primary Pi-free iPhone CoreBluetooth mode)
#if defined(ESP32) && defined(STARDRIVE_ENABLE_BLE) && STARDRIVE_ENABLE_BLE
    if (g_ble_needs_restart_adv) {
        g_ble_needs_restart_adv = false;
        BLEDevice::startAdvertising();
    }
    while (g_ble_q_tail != g_ble_q_head) {
        uint8_t tail = g_ble_q_tail;
        uint8_t local_rx[160];
        size_t local_len = g_ble_q_len[tail];
        if (local_len > sizeof(local_rx)) local_len = sizeof(local_rx);
        memcpy(local_rx, g_ble_q_buf[tail], local_len);
        g_ble_q_tail = (uint8_t)((tail + 1) % SD_BLE_Q_SLOTS);

        const uint8_t* ptr = local_rx;
        while (local_len > 0 && ptr[0] == 0x00) {
            ptr++;
            local_len--;
        }
        if (local_len > 0) {
            uint8_t tx[160];
            size_t tx_len = process_wire_frame(ptr, local_len, tx);
            if (tx_len > 0 && g_ble_connected && g_ble_tx_char != nullptr) {
                g_ble_tx_char->setValue(tx, tx_len);
                g_ble_tx_char->notify();
            }
        }
    }
#endif
}
