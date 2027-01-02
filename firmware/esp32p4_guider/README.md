# StarDrive ESP32-P4 MIPI-CSI Autoguider

Portable, zero-heap C++17 PHD2-style **multi-star autoguider + Axis 2 field derotator** designed for **ESP32-P4** development boards with native 2-lane **MIPI-CSI** Raspberry Pi camera slots (OV5647, IMX219 v2, IMX477 HQ).

## Why ESP32-P4?
- **400 MHz Dual-Core RISC-V + 32 MB PSRAM + Hardware ISP + Native MIPI-CSI** at a fraction of the cost and power of a Raspberry Pi.
- `StarDriveGuiderCore` (`include/stardrive_guider_core.h`) uses **zero dynamic allocation** (`< 4 KB` static SRAM) and processes a `640×480` GRAY8 guide frame in ~3–6 ms, easily sustaining 2–10 Hz closed-loop autoguiding.
- Speaks the exact same **StarDrive binary COBS+CRC16 wire protocol** (`firmware/src/protocol.h`) directly to your **OnStep MaxESP3**, **BTT E3 RRF v1.1**, or **FYSETC E4** stepper board!

## Architecture & Wiring

### Mode A — Standalone Ultralight Field Rig (No Raspberry Pi!)
```
[RPi Camera (CSI)] ──MIPI-CSI──► [ESP32-P4 Autoguider] ──UART TX/RX/GND──► [MaxESP3 / BTT E3 RRF / FYSETC E4]
                                          ▲
                                          │ USB / BLE (StarTrack iPhone sends initial plate-solve GoTo + base sidereal rate)
```
- **UART1 Default Pins** (override in `src/main.cpp` for your specific P4 board pinout):
  - `GPIO 37` (P4 TX) → Motor MCU RX (`Serial2 RX` / `GPIO 16` on MaxESP3 if Wemos removed, or USB-UART RX)
  - `GPIO 38` (P4 RX) → Motor MCU TX
  - `GND` ↔ `GND`

### Mode B — Raspberry Pi Companion Mode
- ESP32-P4 handles MIPI-CSI capture and sub-pixel star centroiding locally, streaming compact JSON star coordinates over USB-Serial to `stardrive-daemon`'s `POST /api/guider/frame` endpoint on Raspberry Pi.

## Run Host Verification Tests (No P4 Hardware Needed)
```bash
clang++ -std=c++17 -O2 -Wall -Wextra \
  -I firmware/src \
  -I firmware/esp32p4_guider/include \
  firmware/esp32p4_guider/test/test_guider_core.cpp \
  -o /tmp/test_p4_guider && /tmp/test_p4_guider
```
