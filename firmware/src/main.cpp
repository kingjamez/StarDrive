#include <Arduino.h>
#include "board_config.h"
#include "protocol.h"
#include "stepper_engine.h"
#include "tmc_driver.h"

#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
  #include <WiFi.h>
  #include <WiFiUdp.h>
  static WiFiUDP g_udp;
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
  // Prevents dropping back-to-back commands (e.g. ConfigDriver(0) + ConfigDriver(1) + EnableAxes)!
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

static StepperEngine g_engine;
static uint8_t g_serial_rx[160];
static size_t  g_serial_rx_len = 0;
static uint32_t g_last_1khz_us = 0;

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
                g_engine.axes[ax].invert_dir = (flags & 1) != 0;
                g_engine.axes[ax].use_soft_limits = (flags & 2) != 0;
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
            rsp_payload[4] = g_engine.fault_flags;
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

    // Optional native ESP32 SoftAP + UDP transport (backup for Pi-free iPhone travel mode)
#if defined(ESP32) && defined(STARDRIVE_ENABLE_WIFI_UDP) && STARDRIVE_ENABLE_WIFI_UDP
    WiFi.mode(WIFI_AP);
    WiFi.softAP(STARDRIVE_WIFI_AP_SSID, STARDRIVE_WIFI_AP_PASS);
    g_udp.begin(STARDRIVE_UDP_PORT);
#endif

    // Native ESP32 BLE GATT UART transport (primary Pi-free iPhone CoreBluetooth link!)
#if defined(ESP32) && defined(STARDRIVE_ENABLE_BLE) && STARDRIVE_ENABLE_BLE
    sd_ble_init();
#endif

    g_last_1khz_us = micros();
}

void loop() {
    // 1. Run 1 kHz smooth acceleration ramp + watchdog enforcement
    uint32_t now_us = micros();
    if ((uint32_t)(now_us - g_last_1khz_us) >= 1000UL) {
        g_last_1khz_us = now_us;
        g_engine.tick_1khz();
    }

    // 2. Service USB-Serial COBS frames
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
            g_serial_rx_len = 0; // overflow reset
        }
    }

    // 3. Service ESP32 Wi-Fi UDP frames (Pi-free travel mode)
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

    // 4. Service ESP32 BLE GATT frames (primary Pi-free iPhone CoreBluetooth mode)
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
