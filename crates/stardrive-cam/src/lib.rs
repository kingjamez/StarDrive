//! StarDrive Unified Multi-Backend Astronomy Camera Layer (`stardrive-cam`).
//!
//! Supports all Mode 4 & Mode 5 camera hardware on Raspberry Pi / Linux SBCs with zero compile-time
//! proprietary SDK dependencies:
//! - **INNO-MAKER CAM-MIPI296RAW-TRIGGER** (Sony IMX296LLR Mono Global Shutter, dual Pi 5 CSI!)
//! - **ZWO ASI USB Cameras** (`ASI120MM`, `ASI220MM`, `ASI174MM`, etc. via runtime `libASICamera2.so`)
//! - **SVBONY USB Cameras** (`SV305`, `SV405`, `SV705`, `SV905` via runtime `libSVBCameraSDK.so`)
//! - **Built-in Synthetic Star-Field Simulator** (`sim:wide` & `sim:guide`) for indoor daylight testing!

pub mod dynlib;
pub mod rpi_csi;
pub mod sim;
pub mod svbony;
pub mod zwo_asi;

use anyhow::{bail, Result};
use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CameraKind {
    RpiCsiImx296,
    ZwoAsi,
    Svbony,
    Simulator,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CameraDescriptor {
    pub id: String,
    pub name: String,
    pub kind: CameraKind,
    pub sensor_hint: String,
    pub max_width: u32,
    pub max_height: u32,
    pub pixel_size_um: f64,
    pub is_mono: bool,
    pub available: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExposureSettings {
    pub exposure_ms: f64,
    pub gain: i32,
    pub bin: u8,
    pub width: u32,
    pub height: u32,
    pub hardware_trigger: bool,
}

impl Default for ExposureSettings {
    fn default() -> Self {
        Self {
            exposure_ms: 500.0,
            gain: 200,
            bin: 1,
            width: 0,
            height: 0,
            hardware_trigger: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct GrayFrame {
    pub width: usize,
    pub height: usize,
    pub exposure_s: f64,
    pub gain: i32,
    pub timestamp_utc: DateTime<Utc>,
    pub data: Vec<u8>,
}

pub trait AstroCamera: Send {
    fn descriptor(&self) -> &CameraDescriptor;
    fn configure(&mut self, settings: ExposureSettings) -> Result<()>;
    fn capture_gray8(&mut self) -> Result<GrayFrame>;
}

/// Discover all connected physical cameras (RPi MIPI-CSI IMX296, ZWO ASI, SVBONY) + built-in Simulators.
pub fn discover_all_cameras() -> Vec<CameraDescriptor> {
    let mut cams = Vec::new();
    cams.extend(rpi_csi::discover_rpi_csi_cameras());
    cams.extend(zwo_asi::discover_zwo_cameras());
    cams.extend(svbony::discover_svbony_cameras());
    cams.push(sim::SimAstroCamera::wide(ExposureSettings::default()).descriptor().clone());
    cams.push(sim::SimAstroCamera::guide(ExposureSettings::default()).descriptor().clone());
    cams
}

/// Open any camera by its descriptor ID (`csi:0`, `csi:1`, `zwo:0`, `svbony:0`, `sim:wide`, `sim:guide`).
pub fn open_camera(id: &str, settings: ExposureSettings) -> Result<Box<dyn AstroCamera>> {
    if id == "sim:wide" {
        return Ok(Box::new(sim::SimAstroCamera::wide(settings)));
    }
    if id == "sim:guide" {
        return Ok(Box::new(sim::SimAstroCamera::guide(settings)));
    }
    if let Some(idx_s) = id.strip_prefix("csi:") {
        let idx: u32 = idx_s.parse()?;
        return Ok(Box::new(rpi_csi::RpiCsiCamera::open(idx, settings)?));
    }
    if let Some(idx_s) = id.strip_prefix("zwo:") {
        let idx: i32 = idx_s.parse()?;
        return Ok(Box::new(zwo_asi::ZwoAsiCamera::open(idx, settings)?));
    }
    if let Some(idx_s) = id.strip_prefix("svbony:") {
        let idx: i32 = idx_s.parse()?;
        return Ok(Box::new(svbony::SvbonyCamera::open(idx, settings)?));
    }
    bail!("Unknown camera id '{id}' (expected csi:N, zwo:N, svbony:N, sim:wide, or sim:guide)");
}

/// Fast zero-dependency astrometric `asinh` auto-stretched 24-bit BMP encoder for instant
/// browser/touchscreen live sky preview (`image/bmp`), with optional red night-vision tint!
pub fn encode_stretched_bmp(frame: &GrayFrame, night_red: bool) -> Vec<u8> {
    let w = frame.width;
    let h = frame.height;
    if w == 0 || h == 0 || frame.data.len() < w * h {
        return Vec::new();
    }

    // Fast histogram background median & robust spread
    let mut hist = [0u32; 256];
    let mut total = 0u32;
    for y in (0..h).step_by(2) {
        let row = &frame.data[y * w..(y + 1) * w];
        for x in (0..w).step_by(2) {
            hist[row[x] as usize] += 1;
            total += 1;
        }
    }
    let half = total / 2;
    let mut acc = 0u32;
    let mut med = 12u8;
    for (v, &c) in hist.iter().enumerate() {
        acc += c;
        if acc >= half {
            med = v as u8;
            break;
        }
    }

    let bg = med as f32;
    let inv_scale = 1.0_f32 / (255.0 - bg).max(20.0);
    let asinh_k = 6.0_f32;
    let inv_asinh_max = 1.0_f32 / asinh_k.asinh();

    let row_bytes = w * 3;
    let pad = (4 - (row_bytes % 4)) % 4;
    let stride = row_bytes + pad;
    let pixel_bytes = stride * h;
    let file_size = 54 + pixel_bytes;

    let mut out = Vec::with_capacity(file_size);
    // BMP file header (14 bytes)
    out.extend_from_slice(b"BM");
    out.extend_from_slice(&(file_size as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&54u32.to_le_bytes());
    // DIB BITMAPINFOHEADER (40 bytes)
    out.extend_from_slice(&40u32.to_le_bytes());
    out.extend_from_slice(&(w as i32).to_le_bytes());
    out.extend_from_slice(&(-(h as i32)).to_le_bytes()); // top-down scanlines!
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&24u16.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&(pixel_bytes as u32).to_le_bytes());
    out.extend_from_slice(&2835i32.to_le_bytes());
    out.extend_from_slice(&2835i32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());

    for y in 0..h {
        let row = &frame.data[y * w..(y + 1) * w];
        for &px in row {
            let norm = ((px as f32 - bg).max(0.0) * inv_scale).min(1.0);
            let s = ((norm * asinh_k).asinh() * inv_asinh_max * 255.0).round().clamp(0.0, 255.0) as u8;
            if night_red {
                out.push(0);      // B
                out.push(s / 8);  // G
                out.push(s);      // R
            } else {
                out.push(s);
                out.push(s);
                out.push(s);
            }
        }
        for _ in 0..pad {
            out.push(0);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulator_wide_and_guide_cameras_capture_and_encode_bmp() {
        let cams = discover_all_cameras();
        assert!(cams.iter().any(|c| c.id == "sim:wide"));
        assert!(cams.iter().any(|c| c.id == "sim:guide"));

        let mut wide = open_camera("sim:wide", ExposureSettings::default()).unwrap();
        let f_w = wide.capture_gray8().unwrap();
        assert_eq!(f_w.width, 640);
        assert_eq!(f_w.height, 480);
        let bmp = encode_stretched_bmp(&f_w, true);
        assert_eq!(&bmp[0..2], b"BM");
        assert_eq!(bmp.len(), 54 + 640 * 480 * 3);

        let mut guide = open_camera("sim:guide", ExposureSettings::default()).unwrap();
        let f_g = guide.capture_gray8().unwrap();
        assert_eq!(f_g.width, 320);
        assert_eq!(f_g.height, 240);
    }
}
