//! Physics-accurate synthetic star-field camera for daylight & indoor bench testing of
//! Mode 4 & Mode 5 dual-camera pipelines (Wide Plate-Solver + Narrow OAG Autoguider).

use crate::{AstroCamera, CameraDescriptor, CameraKind, ExposureSettings, GrayFrame};
use anyhow::Result;
use chrono::Utc;

pub struct SimAstroCamera {
    desc: CameraDescriptor,
    settings: ExposureSettings,
    is_guide: bool,
    frame_idx: u64,
    /// Shared optional drift/shift injection (dx_px, dy_px, rot_deg) for closed-loop guider demos.
    pub injected_shift_px: (f64, f64),
    pub injected_rot_deg: f64,
}

impl SimAstroCamera {
    pub fn wide(settings: ExposureSettings) -> Self {
        Self {
            desc: CameraDescriptor {
                id: "sim:wide".to_string(),
                name: "Sim Wide Plate-Solve Cam (IMX296 Model)".to_string(),
                kind: CameraKind::Simulator,
                sensor_hint: "640x480 Synthetic Wide Starfield".to_string(),
                max_width: 640,
                max_height: 480,
                pixel_size_um: 3.45,
                is_mono: true,
                available: true,
            },
            settings,
            is_guide: false,
            frame_idx: 0,
            injected_shift_px: (0.0, 0.0),
            injected_rot_deg: 0.0,
        }
    }

    pub fn guide(settings: ExposureSettings) -> Self {
        Self {
            desc: CameraDescriptor {
                id: "sim:guide".to_string(),
                name: "Sim Narrow OAG Guide Cam (ASI220MM / IMX296 Model)".to_string(),
                kind: CameraKind::Simulator,
                sensor_hint: "320x240 Synthetic Multi-Star OAG".to_string(),
                max_width: 320,
                max_height: 240,
                pixel_size_um: 4.0,
                is_mono: true,
                available: true,
            },
            settings,
            is_guide: true,
            frame_idx: 0,
            injected_shift_px: (0.0, 0.0),
            injected_rot_deg: 0.0,
        }
    }
}

impl AstroCamera for SimAstroCamera {
    fn descriptor(&self) -> &CameraDescriptor {
        &self.desc
    }

    fn configure(&mut self, settings: ExposureSettings) -> Result<()> {
        self.settings = settings;
        Ok(())
    }

    fn capture_gray8(&mut self) -> Result<GrayFrame> {
        self.frame_idx += 1;
        let (w, h) = if self.is_guide { (320usize, 240usize) } else { (640usize, 480usize) };
        let mut img = vec![14u8; w * h];
        let sigma = 1.6_f64;
        let inv2s2 = 1.0 / (2.0 * sigma * sigma);
        let t = self.frame_idx as f64 * (self.settings.exposure_ms * 0.001).max(0.2);

        // Gentle simulated periodic drift + atmospheric seeing jitter when testing live indoors
        let drift_x = self.injected_shift_px.0 + 1.8 * (t * 0.12).sin();
        let drift_y = self.injected_shift_px.1 + 0.9 * (t * 0.08).cos();
        let theta = self.injected_rot_deg.to_radians();
        let (fcx, fcy) = (w as f64 * 0.5, h as f64 * 0.5);

        let base_stars: &[(f64, f64, f64)] = if self.is_guide {
            &[
                (80.0, 65.0, 175.0),
                (235.0, 72.0, 160.0),
                (165.0, 118.0, 195.0),
                (92.0, 178.0, 150.0),
                (228.0, 185.0, 165.0),
                (150.0, 52.0, 135.0),
            ]
        } else {
            &[
                (112.0, 96.0, 190.0),
                (285.0, 140.0, 210.0),
                (340.0, 225.0, 180.0),
                (475.0, 188.0, 165.0),
                (198.0, 342.0, 175.0),
                (390.0, 365.0, 195.0),
                (542.0, 310.0, 150.0),
                (255.0, 260.0, 145.0),
            ]
        };

        for &(bx, by, amp) in base_stars {
            let ox = bx - fcx;
            let oy = by - fcy;
            let sx = fcx + ox * theta.cos() - oy * theta.sin() + drift_x;
            let sy = fcy + ox * theta.sin() + oy * theta.cos() + drift_y;
            let x0 = (sx.floor() as isize - 6).max(0) as usize;
            let x1 = (sx.ceil() as isize + 6).min(w as isize - 1) as usize;
            let y0 = (sy.floor() as isize - 6).max(0) as usize;
            let y1 = (sy.ceil() as isize + 6).min(h as isize - 1) as usize;
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let dx = x as f64 - sx;
                    let dy = y as f64 - sy;
                    let v = amp * (-(dx * dx + dy * dy) * inv2s2).exp();
                    let cur = img[y * w + x] as f64;
                    img[y * w + x] = (cur + v).clamp(0.0, 255.0).round() as u8;
                }
            }
        }

        // Inject 2 hot pixels so star detector hot-pixel rejection is continuously exercised!
        img[40 * w + 40] = 242;
        img[(h - 35) * w + (w - 45)] = 238;

        Ok(GrayFrame {
            width: w,
            height: h,
            exposure_s: self.settings.exposure_ms * 0.001,
            gain: self.settings.gain,
            timestamp_utc: Utc::now(),
            data: img,
        })
    }
}
