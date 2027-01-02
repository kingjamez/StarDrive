//! Native Raspberry Pi MIPI-CSI Driver for **INNO-MAKER CAM-MIPI296RAW-TRIGGER**
//! (Sony IMX296LLR Monochrome Global Shutter, 1456×1088, 3.45 µm) and all `rpicam`/`libcamera` sensors.
//!
//! Supports BOTH MIPI-CSI camera slots simultaneously on Raspberry Pi 5 (`csi:0` Wide Plate-Solver
//! + `csi:1` Narrow Autoguider!), using a persistent zero-gap `rpicam-vid --codec yuv420 -o -`
//! stream (no ~300 ms process-startup lag between exposures!) with automatic fallback to `rpicam-still`.

use crate::{AstroCamera, CameraDescriptor, CameraKind, ExposureSettings, GrayFrame};
use anyhow::{anyhow, bail, Result};
use chrono::Utc;
use std::io::Read;
use std::process::{Child, ChildStdout, Command, Stdio};

fn rpicam_still_binary() -> Option<&'static str> {
    for bin in ["rpicam-still", "libcamera-still"] {
        if Command::new(bin)
            .arg("--version")
            .output()
            .map(|o| o.status.success())
            .unwrap_or(false)
        {
            return Some(bin);
        }
    }
    None
}

fn rpicam_vid_binary() -> Option<&'static str> {
    for bin in ["rpicam-vid", "libcamera-vid"] {
        if Command::new(bin)
            .arg("--version")
            .output()
            .map(|o| o.status.success())
            .unwrap_or(false)
        {
            return Some(bin);
        }
    }
    None
}

/// Discover all MIPI-CSI cameras attached to Raspberry Pi (including dual CSI slots on Pi 5!).
pub fn discover_rpi_csi_cameras() -> Vec<CameraDescriptor> {
    let Some(bin) = rpicam_still_binary().or_else(rpicam_vid_binary) else {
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

struct VidStream {
    child: Child,
    stdout: ChildStdout,
    yuv_buf: Vec<u8>,
}

impl Drop for VidStream {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

pub struct RpiCsiCamera {
    still_bin: Option<&'static str>,
    vid_bin: Option<&'static str>,
    cam_index: u32,
    desc: CameraDescriptor,
    settings: ExposureSettings,
    width: u32,
    height: u32,
    stream: Option<VidStream>,
}

impl RpiCsiCamera {
    pub fn open(cam_index: u32, settings: ExposureSettings) -> Result<Self> {
        let still_bin = rpicam_still_binary();
        let vid_bin = rpicam_vid_binary();
        if still_bin.is_none() && vid_bin.is_none() {
            return Err(anyhow!(
                "rpicam-vid / rpicam-still not found (install rpicam-apps on Raspberry Pi OS)"
            ));
        }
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
            still_bin,
            vid_bin,
            cam_index,
            desc,
            settings: settings.clone(),
            width: 728,
            height: 544,
            stream: None,
        };
        cam.configure(settings)?;
        Ok(cam)
    }

    fn ensure_vid_stream(&mut self) -> Result<&mut VidStream> {
        if self.stream.is_none() {
            let bin = self
                .vid_bin
                .ok_or_else(|| anyhow!("rpicam-vid unavailable"))?;
            let shutter_us = (self.settings.exposure_ms.clamp(0.1, 5000.0) * 1000.0).round() as u64;
            let analog_gain = (1.0 + (self.settings.gain.max(0) as f64 / 40.0)).clamp(1.0, 16.0);
            let fps = (1000.0 / self.settings.exposure_ms.clamp(50.0, 5000.0)).clamp(0.2, 20.0);

            let mut child = Command::new(bin)
                .args([
                    "--camera",
                    &self.cam_index.to_string(),
                    "--nopreview",
                    "-t",
                    "0",
                    "--codec",
                    "yuv420",
                    "--width",
                    &self.width.to_string(),
                    "--height",
                    &self.height.to_string(),
                    "--framerate",
                    &format!("{fps:.2}"),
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
                .stdout(Stdio::piped())
                .stderr(Stdio::null())
                .spawn()?;

            let stdout = child
                .stdout
                .take()
                .ok_or_else(|| anyhow!("failed to attach rpicam-vid stdout"))?;
            let yuv_len = (self.width as usize) * (self.height as usize) * 3 / 2;
            self.stream = Some(VidStream {
                child,
                stdout,
                yuv_buf: vec![0u8; yuv_len],
            });
        }
        Ok(self.stream.as_mut().unwrap())
    }

    fn capture_via_still(&self) -> Result<GrayFrame> {
        let bin = self
            .still_bin
            .ok_or_else(|| anyhow!("rpicam-still unavailable"))?;
        let shutter_us = (self.settings.exposure_ms.clamp(0.1, 10_000.0) * 1000.0).round() as u64;
        let analog_gain = (1.0 + (self.settings.gain.max(0) as f64 / 40.0)).clamp(1.0, 16.0);

        let out = Command::new(bin)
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
                bin,
                self.cam_index,
                String::from_utf8_lossy(&out.stderr).trim()
            );
        }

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

impl AstroCamera for RpiCsiCamera {
    fn descriptor(&self) -> &CameraDescriptor {
        &self.desc
    }

    fn configure(&mut self, settings: ExposureSettings) -> Result<()> {
        // Close existing persistent video stream so new ROI / shutter / gain take effect immediately
        self.stream = None;
        let bin = settings.bin.clamp(1, 2) as u32;
        let def_w = (self.desc.max_width / bin) & !1;
        let def_h = (self.desc.max_height / bin) & !1;
        self.width = if settings.width > 0 { settings.width & !1 } else { def_w }.max(128);
        self.height = if settings.height > 0 { settings.height & !1 } else { def_h }.max(128);
        self.settings = settings;
        Ok(())
    }

    fn capture_gray8(&mut self) -> Result<GrayFrame> {
        // Prefer zero-gap persistent `rpicam-vid` YUV420 stream for fast guiding & live preview
        if self.vid_bin.is_some() {
            let w = self.width as usize;
            let h = self.height as usize;
            let exp_s = self.settings.exposure_ms * 0.001;
            let gain = self.settings.gain;
            let y_len = w * h;
            match self.ensure_vid_stream() {
                Ok(st) => {
                    if st.stdout.read_exact(&mut st.yuv_buf).is_ok() {
                        return Ok(GrayFrame {
                            width: w,
                            height: h,
                            exposure_s: exp_s,
                            gain,
                            timestamp_utc: Utc::now(),
                            data: st.yuv_buf[..y_len].to_vec(),
                        });
                    }
                    // Stream EOF/broken -> reset and fall back to still capture
                    self.stream = None;
                }
                Err(_) => {
                    self.stream = None;
                }
            }
        }
        self.capture_via_still()
    }
}
