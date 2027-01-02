//! Native Raspberry Pi MIPI-CSI Driver for **INNO-MAKER CAM-MIPI296RAW-TRIGGER**
//! (Sony IMX296LLR Monochrome Global Shutter, 1456×1088, 3.45 µm) and all `rpicam`/`libcamera` sensors.
//!
//! Supports BOTH MIPI-CSI camera slots simultaneously on Raspberry Pi 5 (`csi:0` Wide Plate-Solver
//! + `csi:1` Narrow Autoguider!), extracting uncompressed Y-plane luminance (`--encoding yuv420`,
//! `--denoise off`) for distortion-free sub-pixel star centroiding!

use crate::{AstroCamera, CameraDescriptor, CameraKind, ExposureSettings, GrayFrame};
use anyhow::{anyhow, bail, Result};
use chrono::Utc;
use std::process::Command;

fn rpicam_binary() -> Option<&'static str> {
    for bin in ["rpicam-still", "libcamera-still"] {
        if Command::new(bin).arg("--version").output().map(|o| o.status.success()).unwrap_or(false) {
            return Some(bin);
        }
    }
    None
}

/// Discover all MIPI-CSI cameras attached to Raspberry Pi (including dual CSI slots on Pi 5!).
pub fn discover_rpi_csi_cameras() -> Vec<CameraDescriptor> {
    let Some(bin) = rpicam_binary() else {
        return Vec::new();
    };
    let Ok(out) = Command::new(bin).arg("--list-cameras").output() else {
        return Vec::new();
    };
    let text = format!(
        "{}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    let mut cams = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim();
        // Format: `0 : imx296 [1456x1088 10-bit MONO] (/base/axi/...)`
        if let Some((idx_str, rest)) = trimmed.split_once(':') {
            if let Ok(cam_idx) = idx_str.trim().parse::<u32>() {
                let sensor = rest.split_whitespace().next().unwrap_or("csi");
                let is_imx296 = sensor.to_lowercase().contains("imx296");
                let is_mono = is_imx296 || rest.to_uppercase().contains("MONO");
                let (max_w, max_h, px_um) = if is_imx296 {
                    (1456, 1088, 3.45)
                } else if sensor.to_lowercase().contains("imx477") {
                    (4056, 3040, 1.55)
                } else if sensor.to_lowercase().contains("imx219") {
                    (3280, 2464, 1.12)
                } else {
                    (1456, 1088, 3.45)
                };
                cams.push(CameraDescriptor {
                    id: format!("csi:{cam_idx}"),
                    name: if is_imx296 {
                        format!("RPi CSI #{cam_idx} (INNO-MAKER IMX296 Mono Global Shutter)")
                    } else {
                        format!("RPi CSI #{cam_idx} ({sensor})")
                    },
                    kind: CameraKind::RpiCsiImx296,
                    sensor_hint: rest.trim().to_string(),
                    max_width: max_w,
                    max_height: max_h,
                    pixel_size_um: px_um,
                    is_mono,
                    available: true,
                });
            }
        }
    }
    cams
}

pub struct RpiCsiCamera {
    bin: &'static str,
    cam_index: u32,
    desc: CameraDescriptor,
    settings: ExposureSettings,
    width: u32,
    height: u32,
}

impl RpiCsiCamera {
    pub fn open(cam_index: u32, settings: ExposureSettings) -> Result<Self> {
        let bin = rpicam_binary().ok_or_else(|| {
            anyhow!("rpicam-still / libcamera-still not found (install rpicam-apps on Raspberry Pi OS)")
        })?;
        let discovered = discover_rpi_csi_cameras();
        let desc = discovered
            .into_iter()
            .find(|c| c.id == format!("csi:{cam_index}"))
            .unwrap_or_else(|| CameraDescriptor {
                id: format!("csi:{cam_index}"),
                name: format!("RPi CSI #{cam_index} (IMX296)"),
                kind: CameraKind::RpiCsiImx296,
                sensor_hint: "1456x1088 3.45um Mono Global Shutter".to_string(),
                max_width: 1456,
                max_height: 1088,
                pixel_size_um: 3.45,
                is_mono: true,
                available: true,
            });
        let mut cam = Self {
            bin,
            cam_index,
            desc,
            settings: settings.clone(),
            width: 728,
            height: 544,
        };
        cam.configure(settings)?;
        Ok(cam)
    }
}

impl AstroCamera for RpiCsiCamera {
    fn descriptor(&self) -> &CameraDescriptor {
        &self.desc
    }

    fn configure(&mut self, settings: ExposureSettings) -> Result<()> {
        let bin = settings.bin.clamp(1, 2) as u32;
        let def_w = (self.desc.max_width / bin) & !1;
        let def_h = (self.desc.max_height / bin) & !1;
        self.width = if settings.width > 0 { settings.width & !1 } else { def_w }.max(128);
        self.height = if settings.height > 0 { settings.height & !1 } else { def_h }.max(128);
        self.settings = settings;
        Ok(())
    }

    fn capture_gray8(&mut self) -> Result<GrayFrame> {
        let shutter_us = (self.settings.exposure_ms.clamp(0.1, 10_000.0) * 1000.0).round() as u64;
        // Map Astro gain (0..600) cleanly into libcamera analog gain (1.0..16.0 for IMX296)
        let analog_gain = (1.0 + (self.settings.gain.max(0) as f64 / 40.0)).clamp(1.0, 16.0);

        let out = Command::new(self.bin)
            .args([
                "--camera",
                &self.cam_index.to_string(),
                "--nopreview",
                "--immediate",
                "--width",
                &self.width.to_string(),
                "--height",
                &self.height.to_string(),
                "--encoding",
                "yuv420",
                "--shutter",
                &shutter_us.to_string(),
                "--gain",
                &format!("{analog_gain:.2}"),
                "--awbgains",
                "1,1",
                "--denoise",
                "off",
                "-o",
                "-",
            ])
            .output()?;

        if !out.status.success() {
            bail!(
                "{} failed on csi:{}: {}",
                self.bin,
                self.cam_index,
                String::from_utf8_lossy(&out.stderr).trim()
            );
        }

        // In YUV420 planar format, the first `width * height` bytes are the exact uncompressed 8-bit Y luminance plane!
        let y_len = (self.width as usize) * (self.height as usize);
        if out.stdout.len() < y_len {
            bail!(
                "Short YUV420 frame from csi:{}: got {} bytes, expected >= {y_len}",
                self.cam_index,
                out.stdout.len()
            );
        }
        Ok(GrayFrame {
            width: self.width as usize,
            height: self.height as usize,
            exposure_s: self.settings.exposure_ms * 0.001,
            gain: self.settings.gain,
            timestamp_utc: Utc::now(),
            data: out.stdout[..y_len].to_vec(),
        })
    }
}
