# StarDrive — Morning Bench Checkout Checklist (BTT E3 RRF v1.1 + Linux SBC)

## 1. OnStep Box Inspection (Confirmed: Standard MaxESP4!)
- [x] Identified Dobsonian OnStep board: **Standard MaxESP4** (ESP32S, 4× TMC2209 UART on `TX=GPIO4 / RX=GPIO39`, `STEP/DIR`: Az `18/0`, Alt `27/26`, Rot `2/15`, Foc `19/15`, shared `EN=5`).
- [ ] Before flashing StarDrive onto MaxESP4, save a 1:1 4 MB backup of your working OnStepX flash (`esptool.py read_flash 0x0 0x400000 maxesp4_onstepx_backup.bin`).
- [ ] Note rough Dobsonian mechanical gear ratio (worm/belt/friction) and supply voltage (`12V` vs `24V`).

## 2. BigTreeTech E3 RRF v1.1 Bench Bring-Up
- [ ] Copy compiled `firmware/.pio/build/btt_e3_rrf/firmware.bin` onto a FAT32 microSD card.
- [ ] Insert SD card into BTT E3 RRF, power on with **12V or 24V** (connect ONE spare NEMA-17 motor to **X / MOT-X** before powering on; never disconnect a stepper while powered!).
- [ ] Confirm SD card `firmware.bin` renamed to `FIRMWARE.CUR` (bootloader flashed cleanly).
- [ ] Plug USB-C from BTT E3 RRF into Mac or Raspberry Pi / BTT Pi v1.2.1; find device (`/dev/cu.usbmodem*` on Mac or `/dev/ttyACM0` / `/dev/serial/by-id/*` on Linux).
- [ ] Run `stardrive-cli --port <PORT> ping` → verify `PONG: BigTreeTech E3 RRF v1.1 (STM32F407) | fw 0.1 | ISR 50000 Hz`.
- [ ] Run `stardrive-cli --port <PORT> config-tmc --axis 0 --run-ma 800 --hold-ma 350 --microsteps 64 --stealth true`.
- [ ] Run `stardrive-cli --port <PORT> enable --mask 1` → verify motor shaft holds firm and cool/silent.
- [ ] Run `stardrive-cli --port <PORT> move --az-steps 12800 --max-vel 6000 --accel 12000` → verify smooth 1 full revolution (`200 * 64 = 12800` steps) with crisp accel/decel!
- [ ] Run `stardrive-cli --port <PORT> velocity-sweep --axis 0 --peak-sps 8000` → verify whisper-smooth creep at `10 steps/s` (sidereal!) AND rapid spin at `8000 steps/s` (Avata 2!).
- [ ] Verify deadman safety: unplug/Ctrl-C during velocity sweep → motor smoothly decelerates to 0 within `350 ms`!

## 3. Linux SBC Test (Raspberry Pi 3/4/5 or BTT Pi v1.2.1)
- [ ] Copy/build `stardrive-daemon` on Pi / BTT Pi v1.2.1 and start with `--serial /dev/ttyACM0`.
- [ ] Hit `curl http://<pi-ip>:8080/api/status` and confirm live JSON telemetry from BTT E3 RRF.
- [ ] Connect SkySafari / StarTrack LX200 to `<pi-ip>:4030` and confirm handshake.
