#!/usr/bin/env bash
# ============================================================================
# StarDrive Raspberry Pi Mode 4 / Mode 5 Setup & Touchscreen Kiosk Installer
#
# Configures a Raspberry Pi 3 / 4 / 5 (64-bit Raspberry Pi OS Lite) for:
#   1. INNO-MAKER CAM-MIPI296RAW-TRIGGER (Sony IMX296LLR Mono Global Shutter)
#      - Supports BOTH MIPI-CSI slots simultaneously on Raspberry Pi 5!
#   2. ZWO ASI (ASI120MM / ASI220MM / ASI174MM) & SVBONY USB udev rules
#   3. `stardrive-daemon` systemd service (auto-start on boot, :8080 Web UI + :4030 LX200)
#   4. Optional lightweight Wayland Touchscreen Kiosk (`cage` + Chromium) on attached screen!
# ============================================================================
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "Run as root: sudo bash scripts/install_rpi_kiosk.sh [--kiosk] [--dual-imx296]"
  exit 1
fi

INSTALL_KIOSK=false
DUAL_IMX296=false
for arg in "$@"; do
  case "$arg" in
    --kiosk) INSTALL_KIOSK=true ;;
    --dual-imx296) DUAL_IMX296=true ;;
  esac
done

TARGET_USER="${SUDO_USER:-pi}"
BOOT_CFG="/boot/firmware/config.txt"
[[ -f "$BOOT_CFG" ]] || BOOT_CFG="/boot/config.txt"

echo "==> [1/4] Configuring INNO-MAKER IMX296 Global Shutter MIPI-CSI overlay in $BOOT_CFG..."
if [[ -f "$BOOT_CFG" ]]; then
  cp -n "$BOOT_CFG" "${BOOT_CFG}.stardrive.bak" || true
  if ! grep -q "dtoverlay=imx296" "$BOOT_CFG"; then
    {
      echo ""
      echo "# StarDrive Mode 4/5: INNO-MAKER CAM-MIPI296RAW-TRIGGER (Sony IMX296LLR Mono Global Shutter)"
      echo "camera_auto_detect=0"
      if $DUAL_IMX296; then
        echo "dtoverlay=imx296,cam0"
        echo "dtoverlay=imx296,cam1"
      else
        echo "dtoverlay=imx296"
      fi
    } >> "$BOOT_CFG"
    echo "    Added IMX296 overlay (reboot required to activate MIPI-CSI)."
  else
    echo "    IMX296 overlay already present."
  fi
fi

echo "==> [2/4] Installing ZWO ASI & SVBONY USB udev rules + rpicam-apps..."
cat > /etc/udev/rules.d/99-stardrive-astro-cams.rules << 'EOF'
# ZWO ASI USB2/USB3 Cameras (ASI120MM, ASI220MM, ASI174MM, etc.)
ACTION=="add", ATTR{idVendor}=="03c3", MODE="0666", GROUP="plugdev"
# SVBONY USB Astronomy Cameras
ACTION=="add", ATTR{idVendor}=="f266", MODE="0666", GROUP="plugdev"
# USB-Serial Stepper Controllers (CP2102 MaxESP3, CH340 FYSETC E4, STM32 BTT E3 RRF)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", MODE="0666", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", MODE="0666", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", MODE="0666", GROUP="dialout"
EOF
udevadm control --reload-rules || true
udevadm trigger || true

echo "==> [3/4] Installing stardrive-daemon systemd service..."
cat > /etc/systemd/system/stardrive-daemon.service << EOF
[Unit]
Description=StarDrive Mode 4/5 Observatory & Autoguider Daemon
After=network-online.target

[Service]
Type=simple
User=${TARGET_USER}
ExecStart=/usr/local/bin/stardrive-daemon --http 0.0.0.0:8080 --lx200 0.0.0.0:4030 --guide-cam csi:0
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
echo "    Service written to /etc/systemd/system/stardrive-daemon.service"
echo "    (Copy compiled binary to /usr/local/bin/stardrive-daemon and run: sudo systemctl enable --now stardrive-daemon)"

if $INSTALL_KIOSK; then
  echo "==> [4/4] Installing ultra-lightweight Wayland Touchscreen Kiosk (cage + chromium)..."
  apt-get update -qq
  apt-get install -y --no-install-recommends cage chromium xwayland seatd
  cat > /etc/systemd/system/stardrive-kiosk.service << EOF
[Unit]
Description=StarDrive Touchscreen Web UI Kiosk
After=stardrive-daemon.service

[Service]
Type=simple
User=${TARGET_USER}
PAMName=login
TTYPath=/dev/tty1
StandardInput=tty
StandardOutput=journal
ExecStart=/usr/bin/cage -s -- /usr/bin/chromium --kiosk --noerrdialogs --disable-infobars --check-for-update-interval=31536000 http://127.0.0.1:8080
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
  systemctl daemon-reload
  echo "    Kiosk service written! Enable with: sudo systemctl enable stardrive-kiosk"
else
  echo "==> [4/4] Skipping local touchscreen kiosk (re-run with --kiosk to auto-boot UI on attached DSI/HDMI screen)."
fi

echo ""
echo "Done! Notes for ZWO ASI120MM/220MM/174MM & SVBONY:"
echo "  - Place ZWO's ARM64 libASICamera2.so into /usr/local/lib/ (loaded dynamically at runtime)"
echo "  - Place SVBONY's ARM64 libSVBCameraSDK.so into /usr/local/lib/ (loaded dynamically at runtime)"
echo "  - Open http://<pi-ip>:8080 from your iPhone, laptop, or attached Pi touchscreen!"
