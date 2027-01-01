# StarDrive — Klipper-Style Universal Az/El Stepper Controller

A shared, encoder-free, Klipper-inspired motion control platform powering **two** Az/El optical pointing applications with the exact same motor board, MCU firmware, and wire protocol:

1. **Encoder-Free Dobsonian Telescope Control (`stardrive-mount`):**
   - Replaces OnStep axis encoders using **15-second 3D plate-solve self-calibration** (extracts exact `steps/deg`, motor polarity, mechanical backlash, AND un-level ground tilt automatically from a ~3° Az/Alt wiggle!).
   - **Closed-Loop Plate-Solve GoTo** (Slew → Plate Solve → Micro-Slew → Lock).
   - **Continuous Tilted-Base Alt-Az Sidereal Velocity Tracking** (plus optional PHD2 multi-star velocity trim and Axis 2 field derotator).
   - Works in **Full Linux SBC Mode** (Raspberry Pi 3/4/5, BigTreeTech Pi v1.2.1, or any Linux host over USB-Serial + LX200 `:4030` + REST `:8080`) **AND Pi-Free Travel Mode** (iPhone `StarTrack` → Wi-Fi UDP → ESP32 MCU with 45 s sidereal coast watchdog).

2. **High-Speed Optical Drone Tracker (`stardrive-drone`):**
   - Sized for fast aerial targets up to a **DJI Avata 2** in Manual mode (`27 m/s` @ `≥ 50 yards` ≈ `34°/s` peak angular rate; gimbal rated to `90°/s`).
   - 30–60 Hz world-velocity Alpha-Beta estimator + Feed-Forward + PD velocity loop streaming low-latency `SET_VELOCITY` packets over USB-Serial (with strict 350 ms deadman watchdog).

---

## Architecture

```
┌─────────────────────────────────────────────────────────────────────────┐
│  HOST ("The Brains" — Any Linux SBC: Pi 3/4/5, BTT Pi v1.2.1, or iOS)  │
│  ┌──────────────────────┐        ┌───────────────────────────────────┐  │
│  │ stardrive-mount      │        │ stardrive-drone                   │  │
│  │ • 3D Self-Cal        │        │ • 30–60 Hz CV Error -> World Vel  │  │
│  │ • Tilted Alt-Az Vel  │        │ • Feed-Forward + PD Velocity Loop │  │
│  │ • Closed-Loop GoTo   │        │ • Occlusion Coasting              │  │
│  │ • PHD2 Vel Trim      │        └───────────────────────────────────┘  │
│  └──────────┬───────────┘                       │                       │
│             └────────────────┬──────────────────┘                       │
│                              ▼                                          │
│                   stardrive-proto (COBS + CRC16)                        │
│              USB-Serial (Linux/Mac) | Wi-Fi UDP (ESP32)                 │
└──────────────────────────────┼──────────────────────────────────────────┘
                               ▼
┌─────────────────────────────────────────────────────────────────────────┐
│  MCU ("Dumb Real-Time Stepper Engine" — firmware/)                      │
│  • BigTreeTech E3 RRF v1.1 (STM32F407, 4× onboard TMC2209)              │
│  • FYSETC E4 v1.0 (ESP32, 4× onboard TMC2209 + native Wi-Fi UDP)        │
│  • 50 kHz Fixed-Rate Q32.32 DDS Phase Accumulator (0.0001..40k steps/s) │
│  • Dual Watchdog: StrictFast (350ms) vs SiderealCoast (45s)             │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## Quick Start

### 1. Run Zero-Hardware Physics Simulations (Mac / Linux)
```bash
cargo test --workspace
cargo run --release -p stardrive-cli -- demo-dobsonian
cargo run --release -p stardrive-cli -- demo-avata2
```

### 2. Build & Flash Firmware (`firmware/`)
#### BigTreeTech E3 RRF v1.1 (STM32F407 — SD Card Flash)
```bash
cd firmware
pio run -e btt_e3_rrf
```
Copy `firmware/.pio/build/btt_e3_rrf/firmware.bin` to the root of a **FAT32 microSD card**, insert into the BTT E3 RRF, and power-cycle (the 32 KiB bootloader flashes automatically and renames it `FIRMWARE.CUR`).

#### OnStep MaxESP4 (Standard ESP32 PCB — 100% Reversible OnStepX Backup + Flash!)
Before flashing StarDrive onto your MaxESP4, dump your complete working 4 MB OnStepX flash + NVS settings:
```bash
# 1. Backup existing OnStepX + settings (restore anytime with `write_flash 0x0 maxesp4_onstepx_backup.bin`)
python3 ~/.platformio/packages/tool-esptoolpy/esptool.py --port /dev/cu.usbserial-* read_flash 0x0 0x400000 maxesp4_onstepx_backup.bin

# 2. Flash StarDrive (USB-Serial + Wi-Fi SoftAP `StarDrive-MaxESP4` / `stardrive` :4040)
cd firmware
pio run -e maxesp4 -t upload
```

#### FYSETC E4 v1.0 (ESP32 — USB Flash + Wi-Fi SoftAP `StarDrive-E4` / `stardrive`)
```bash
cd firmware
pio run -e fysetc_e4 -t upload
```

### 3. Bench-Test Real Motors Over USB-Serial
```bash
# 1. Verify board & 50 kHz ISR
cargo run --release -p stardrive-cli -- --port /dev/cu.usbmodem* ping

# 2. Configure TMC2209 on Axis 0 (X / Azimuth): 800mA, 64x microsteps, stealthChop
cargo run --release -p stardrive-cli -- --port /dev/cu.usbmodem* config-tmc --axis 0 --run-ma 800 --hold-ma 350 --microsteps 64 --stealth true

# 3. Enable Axis 0 + Axis 1 (mask 3) and run sidereal -> high-speed velocity sweep!
cargo run --release -p stardrive-cli -- --port /dev/cu.usbmodem* enable --mask 3
cargo run --release -p stardrive-cli -- --port /dev/cu.usbmodem* velocity-sweep --axis 0 --peak-sps 6000
```

### 4. Run Headless Daemon on Raspberry Pi 3/4/5 or BTT Pi v1.2.1
```bash
# On any Linux SBC (Raspberry Pi OS / Armbian / BTT CB1 OS):
cargo build --release -p stardrive-daemon
./target/release/stardrive-daemon --config config/dobsonian_example.toml --serial /dev/ttyACM0
```
- REST API: `http://<pi-ip>:8080/api/status`
- SkySafari / StarTrack LX200 Bridge: `<pi-ip>:4030`
