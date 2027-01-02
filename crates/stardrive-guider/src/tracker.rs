//! PHD2-Style Multi-Star Rigid-Transform (Translation + Field Rotation) Autoguider.
//!
//! Tracks up to 12 guide stars simultaneously using SNR-weighted 2D Procrustes/Kabsch alignment
//! to separate pure optical translation `(dx_px, dy_px)` from Alt-Az field rotation `dtheta_deg`.
//! Outputs continuous `GuideVelocityTrim { az_dps, alt_dps, rot_dps }` for zero-jerk guiding!

use crate::calibrate::GuideCameraCalibration;
use crate::stars::{detect_guide_stars_u8, GuideStar, StarDetectConfig};
use serde::{Deserialize, Serialize};
use stardrive_mount::GuideVelocityTrim;
use std::collections::VecDeque;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GuiderConfig {
    pub detect: StarDetectConfig,
    /// Maximum star matching search radius in pixels from reference constellation (default 18 px).
    pub search_radius_px: f64,
    /// Ignore errors smaller than this deadband (arcsec) to avoid chasing seeing (default 0.25").
    pub min_move_arcsec: f64,
    /// Proportional aggressiveness (`1/sec`) converting angular error (deg) -> velocity trim (deg/s).
    pub kp_az: f64,
    pub kp_alt: f64,
    pub kp_rot: f64,
    /// Integral gain (`1/sec²`) eliminating persistent gear-ratio / polar-tilt drift.
    pub ki_az: f64,
    pub ki_alt: f64,
    pub ki_rot: f64,
    /// Maximum integral clamp (deg/sec).
    pub max_integral_dps: f64,
    /// Maximum total velocity trim per axis (deg/sec).
    pub max_trim_dps: f64,
    /// Exponential smoothing factor (0.0 = none, 0.25 = light seeing hysteresis).
    pub hysteresis: f64,
    /// Enable optical field-rotation trim (`rot_dps`) for Axis 2 derotator when present.
    pub enable_rotator_guiding: bool,
}

impl Default for GuiderConfig {
    fn default() -> Self {
        Self {
            detect: StarDetectConfig::default(),
            search_radius_px: 18.0,
            min_move_arcsec: 0.25,
            kp_az: 0.85,
            kp_alt: 0.85,
            kp_rot: 0.65,
            ki_az: 0.20,
            ki_alt: 0.20,
            ki_rot: 0.12,
            max_integral_dps: 0.025,
            max_trim_dps: 0.05,
            hysteresis: 0.15,
            enable_rotator_guiding: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GuiderState {
    Idle,
    LockedGuiding,
    StarLostCoasting,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GuiderTelemetry {
    pub state: GuiderState,
    pub locked_stars: usize,
    pub reference_stars: usize,
    pub mean_snr: f64,
    pub mean_hfr_px: f64,
    pub err_az_arcsec: f64,
    pub err_alt_arcsec: f64,
    pub err_rot_deg: f64,
    pub rms_az_arcsec: f64,
    pub rms_alt_arcsec: f64,
    pub rms_total_arcsec: f64,
    pub rms_rot_deg: f64,
    pub trim: GuideVelocityTrim,
    pub frame_count: u64,
}

pub struct AutoGuider {
    pub config: GuiderConfig,
    pub calibration: GuideCameraCalibration,
    frame_center: (f64, f64),
    state: GuiderState,
    ref_stars: Vec<GuideStar>,
    int_az_dps: f64,
    int_alt_dps: f64,
    int_rot_dps: f64,
    prev_trim: GuideVelocityTrim,
    history_az: VecDeque<f64>,
    history_alt: VecDeque<f64>,
    history_rot: VecDeque<f64>,
    frame_count: u64,
    last_telemetry: Option<GuiderTelemetry>,
}

impl AutoGuider {
    pub fn new(
        config: GuiderConfig,
        calibration: GuideCameraCalibration,
        frame_width: usize,
        frame_height: usize,
    ) -> Self {
        Self {
            config,
            calibration,
            frame_center: (frame_width as f64 * 0.5, frame_height as f64 * 0.5),
            state: GuiderState::Idle,
            ref_stars: Vec::new(),
            int_az_dps: 0.0,
            int_alt_dps: 0.0,
            int_rot_dps: 0.0,
            prev_trim: GuideVelocityTrim::default(),
            history_az: VecDeque::with_capacity(64),
            history_alt: VecDeque::with_capacity(64),
            history_rot: VecDeque::with_capacity(64),
            frame_count: 0,
            last_telemetry: None,
        }
    }

    pub fn state(&self) -> GuiderState {
        self.state
    }

    pub fn last_telemetry(&self) -> Option<&GuiderTelemetry> {
        self.last_telemetry.as_ref()
    }

    /// Lock onto the current multi-star constellation from a GRAY8 guide camera frame.
    pub fn lock_from_frame_u8(&mut self, frame: &[u8], width: usize, height: usize) -> usize {
        self.frame_center = (width as f64 * 0.5, height as f64 * 0.5);
        let stars = detect_guide_stars_u8(frame, width, height, &self.config.detect);
        self.lock_stars(stars)
    }

    /// Lock onto a pre-detected list of guide stars (e.g. streamed from ESP32-P4 or StarStack!).
    pub fn lock_stars(&mut self, stars: Vec<GuideStar>) -> usize {
        self.ref_stars = stars;
        self.int_az_dps = 0.0;
        self.int_alt_dps = 0.0;
        self.int_rot_dps = 0.0;
        self.prev_trim = GuideVelocityTrim::default();
        self.history_az.clear();
        self.history_alt.clear();
        self.history_rot.clear();
        self.frame_count = 0;
        self.state = if self.ref_stars.is_empty() {
            GuiderState::Idle
        } else {
            GuiderState::LockedGuiding
        };
        self.ref_stars.len()
    }

    pub fn stop(&mut self) {
        self.state = GuiderState::Idle;
        self.ref_stars.clear();
        self.prev_trim = GuideVelocityTrim::default();
    }

    /// Process a raw GRAY8 guide frame and return updated telemetry + `GuideVelocityTrim`.
    pub fn process_frame_u8(
        &mut self,
        frame: &[u8],
        width: usize,
        height: usize,
        dt_s: f64,
    ) -> GuiderTelemetry {
        let stars = detect_guide_stars_u8(frame, width, height, &self.config.detect);
        self.process_stars(&stars, dt_s)
    }

    /// Process a frame's detected stars against the locked multi-star constellation.
    pub fn process_stars(&mut self, cur_stars: &[GuideStar], dt_s: f64) -> GuiderTelemetry {
        self.frame_count += 1;
        let dt = dt_s.clamp(0.01, 5.0);

        if self.ref_stars.is_empty() {
            let tel = self.make_idle_telemetry();
            self.last_telemetry = Some(tel.clone());
            return tel;
        }

        // 1. Match each reference star to its nearest current star within search_radius_px
        let r2_max = self.config.search_radius_px * self.config.search_radius_px;
        let mut pairs: Vec<(GuideStar, GuideStar, f64)> = Vec::with_capacity(self.ref_stars.len());
        for &r in &self.ref_stars {
            let mut best: Option<(GuideStar, f64)> = None;
            for &c in cur_stars {
                let dx = c.x - r.x;
                let dy = c.y - r.y;
                let d2 = dx * dx + dy * dy;
                if d2 <= r2_max && best.map_or(true, |b| d2 < b.1) {
                    best = Some((c, d2));
                }
            }
            if let Some((c, _)) = best {
                // SNR weight capped so one super-bright star doesn't drown out the other 8 stars
                let w = c.snr.clamp(1.0, 50.0);
                pairs.push((r, c, w));
            }
        }

        // Robust median-shift outlier rejection when >= 4 stars matched (rejects clouds / passing satellites!)
        if pairs.len() >= 4 {
            let mut dxs: Vec<f64> = pairs.iter().map(|(r, c, _)| c.x - r.x).collect();
            let mut dys: Vec<f64> = pairs.iter().map(|(r, c, _)| c.y - r.y).collect();
            dxs.sort_by(|a, b| a.total_cmp(b));
            dys.sort_by(|a, b| a.total_cmp(b));
            let mx = dxs[dxs.len() / 2];
            let my = dys[dys.len() / 2];
            let filtered: Vec<_> = pairs
                .iter()
                .copied()
                .filter(|(r, c, _)| {
                    let ex = (c.x - r.x) - mx;
                    let ey = (c.y - r.y) - my;
                    ex * ex + ey * ey <= 16.0 // within 4 px of consensus shift
                })
                .collect();
            if !filtered.is_empty() {
                pairs = filtered;
            }
        }

        if pairs.is_empty() {
            // Star lost (brief cloud) -> smoothly decay trim to zero while sidereal model coasts!
            self.state = GuiderState::StarLostCoasting;
            self.prev_trim.az_dps *= 0.5;
            self.prev_trim.alt_dps *= 0.5;
            self.prev_trim.rot_dps *= 0.5;
            let tel = GuiderTelemetry {
                state: self.state,
                locked_stars: 0,
                reference_stars: self.ref_stars.len(),
                mean_snr: 0.0,
                mean_hfr_px: 0.0,
                err_az_arcsec: 0.0,
                err_alt_arcsec: 0.0,
                err_rot_deg: 0.0,
                rms_az_arcsec: rms(&self.history_az),
                rms_alt_arcsec: rms(&self.history_alt),
                rms_total_arcsec: (rms(&self.history_az).powi(2) + rms(&self.history_alt).powi(2)).sqrt(),
                rms_rot_deg: rms(&self.history_rot),
                trim: self.prev_trim,
                frame_count: self.frame_count,
            };
            self.last_telemetry = Some(tel.clone());
            return tel;
        }

        self.state = GuiderState::LockedGuiding;

        // 2. SNR-weighted 2D Kabsch / Procrustes rigid transform:
        //    Solves BOTH optical-center translation (dx_px, dy_px) AND field rotation `dtheta_rad`!
        let mut sum_w = 0.0;
        let mut rx_mean = 0.0;
        let mut ry_mean = 0.0;
        let mut cx_mean = 0.0;
        let mut cy_mean = 0.0;
        let mut sum_snr = 0.0;
        let mut sum_hfr = 0.0;
        for &(r, c, w) in &pairs {
            sum_w += w;
            rx_mean += w * r.x;
            ry_mean += w * r.y;
            cx_mean += w * c.x;
            cy_mean += w * c.y;
            sum_snr += c.snr;
            sum_hfr += c.hfr_px;
        }
        rx_mean /= sum_w;
        ry_mean /= sum_w;
        cx_mean /= sum_w;
        cy_mean /= sum_w;

        let mut dtheta_rad = 0.0;
        if pairs.len() >= 2 {
            let mut dot = 0.0;
            let mut cross = 0.0;
            let mut spread_sq = 0.0;
            for &(r, c, w) in &pairs {
                let prx = r.x - rx_mean;
                let pry = r.y - ry_mean;
                let pcx = c.x - cx_mean;
                let pcy = c.y - cy_mean;
                dot += w * (prx * pcx + pry * pcy);
                cross += w * (prx * pcy - pry * pcx);
                spread_sq += w * (prx * prx + pry * pry);
            }
            if spread_sq > 100.0 * sum_w {
                dtheta_rad = cross.atan2(dot);
            }
        }

        // Evaluate rigid shift at the optical frame center (decouples field rotation from off-axis OAG translation!)
        let (fcx, fcy) = self.frame_center;
        let cos_t = dtheta_rad.cos();
        let sin_t = dtheta_rad.sin();
        let ox = fcx - rx_mean;
        let oy = fcy - ry_mean;
        let rotated_center_x = cx_mean + cos_t * ox - sin_t * oy;
        let rotated_center_y = cy_mean + sin_t * ox + cos_t * oy;
        let dx_px = rotated_center_x - fcx;
        let dy_px = rotated_center_y - fcy;

        // 3. Map pixel displacement -> mount angular error (deg) via calibrated 2×2 Jacobian
        let (err_az_deg, err_alt_deg) = self.calibration.px_to_mount_deg(dx_px, dy_px);
        let err_az_arcsec = err_az_deg * 3600.0;
        let err_alt_arcsec = err_alt_deg * 3600.0;
        let parity_sign = if self.calibration.mirrored_parity { -1.0 } else { 1.0 };
        let err_rot_deg = parity_sign * dtheta_rad.to_degrees();

        // Update rolling 60-frame RMS windows
        push_window(&mut self.history_az, err_az_arcsec, 60);
        push_window(&mut self.history_alt, err_alt_arcsec, 60);
        push_window(&mut self.history_rot, err_rot_deg, 60);

        // 4. Deadband + Anti-Windup PI Velocity Controller (negated error drives star back to lock!)
        let deadband_deg = self.config.min_move_arcsec / 3600.0;
        let eff_az = apply_deadband(err_az_deg, deadband_deg);
        let eff_alt = apply_deadband(err_alt_deg, deadband_deg);
        let eff_rot = apply_deadband(err_rot_deg, 0.01);

        let icap = self.config.max_integral_dps;
        self.int_az_dps = (self.int_az_dps - self.config.ki_az * eff_az * dt).clamp(-icap, icap);
        self.int_alt_dps = (self.int_alt_dps - self.config.ki_alt * eff_alt * dt).clamp(-icap, icap);
        if self.config.enable_rotator_guiding {
            self.int_rot_dps = (self.int_rot_dps - self.config.ki_rot * eff_rot * dt).clamp(-icap, icap);
        }

        let tcap = self.config.max_trim_dps;
        let raw_az = (-self.config.kp_az * eff_az + self.int_az_dps).clamp(-tcap, tcap);
        let raw_alt = (-self.config.kp_alt * eff_alt + self.int_alt_dps).clamp(-tcap, tcap);
        let raw_rot = if self.config.enable_rotator_guiding {
            (-self.config.kp_rot * eff_rot + self.int_rot_dps).clamp(-tcap, tcap)
        } else {
            0.0
        };

        let h = self.config.hysteresis.clamp(0.0, 0.8);
        let trim = GuideVelocityTrim {
            az_dps: h * self.prev_trim.az_dps + (1.0 - h) * raw_az,
            alt_dps: h * self.prev_trim.alt_dps + (1.0 - h) * raw_alt,
            rot_dps: h * self.prev_trim.rot_dps + (1.0 - h) * raw_rot,
        };
        self.prev_trim = trim;

        let rms_az = rms(&self.history_az);
        let rms_alt = rms(&self.history_alt);
        let tel = GuiderTelemetry {
            state: self.state,
            locked_stars: pairs.len(),
            reference_stars: self.ref_stars.len(),
            mean_snr: sum_snr / pairs.len() as f64,
            mean_hfr_px: sum_hfr / pairs.len() as f64,
            err_az_arcsec,
            err_alt_arcsec,
            err_rot_deg,
            rms_az_arcsec: rms_az,
            rms_alt_arcsec: rms_alt,
            rms_total_arcsec: (rms_az * rms_az + rms_alt * rms_alt).sqrt(),
            rms_rot_deg: rms(&self.history_rot),
            trim,
            frame_count: self.frame_count,
        };
        self.last_telemetry = Some(tel.clone());
        tel
    }

    fn make_idle_telemetry(&self) -> GuiderTelemetry {
        GuiderTelemetry {
            state: GuiderState::Idle,
            locked_stars: 0,
            reference_stars: 0,
            mean_snr: 0.0,
            mean_hfr_px: 0.0,
            err_az_arcsec: 0.0,
            err_alt_arcsec: 0.0,
            err_rot_deg: 0.0,
            rms_az_arcsec: 0.0,
            rms_alt_arcsec: 0.0,
            rms_total_arcsec: 0.0,
            rms_rot_deg: 0.0,
            trim: GuideVelocityTrim::default(),
            frame_count: self.frame_count,
        }
    }
}

fn apply_deadband(v: f64, band: f64) -> f64 {
    if v.abs() <= band {
        0.0
    } else {
        v - v.signum() * band
    }
}

fn push_window(q: &mut VecDeque<f64>, v: f64, max_len: usize) {
    if q.len() >= max_len {
        q.pop_front();
    }
    q.push_back(v);
}

fn rms(q: &VecDeque<f64>) -> f64 {
    if q.is_empty() {
        return 0.0;
    }
    let sum: f64 = q.iter().map(|v| v * v).sum();
    (sum / q.len() as f64).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calibrate::calibrate_guide_camera;
    use chrono::{Duration, TimeZone, Utc};
    use nalgebra::Vector3;
    use stardrive_mount::{EquatorialCoord, GotoConfig, MountCalibration, MountController, ObserverLocation};
    use stardrive_proto::transport::MockTransport;
    use stardrive_proto::{Command, McuTransport, MockMcu, MockMcuConfig, MAX_AXES};
    use std::sync::{Arc, Mutex};

    /// Render a realistic synthetic 8-bit guide camera frame with Gaussian PSF stars + hot pixels!
    fn render_star_field(
        width: usize,
        height: usize,
        stars: &[(f64, f64, f64)], // (x, y, peak_adu)
        hot_pixels: &[(usize, usize)],
    ) -> Vec<u8> {
        let mut img = vec![14u8; width * height];
        let sigma = 1.6_f64;
        let inv2s2 = 1.0 / (2.0 * sigma * sigma);
        for &(sx, sy, amp) in stars {
            let x0 = (sx.floor() as isize - 6).max(0) as usize;
            let x1 = (sx.ceil() as isize + 6).min(width as isize - 1) as usize;
            let y0 = (sy.floor() as isize - 6).max(0) as usize;
            let y1 = (sy.ceil() as isize + 6).min(height as isize - 1) as usize;
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let dx = x as f64 - sx;
                    let dy = y as f64 - sy;
                    let v = amp * (-(dx * dx + dy * dy) * inv2s2).exp();
                    let cur = img[y * width + x] as f64;
                    img[y * width + x] = (cur + v).clamp(0.0, 255.0).round() as u8;
                }
            }
        }
        // Inject single-pixel hot pixels (must be rejected by detector!)
        for &(hx, hy) in hot_pixels {
            if hx < width && hy < height {
                img[hy * width + hx] = 240;
            }
        }
        img
    }

    #[test]
    fn subpixel_centroid_detector_rejects_hot_pixels_within_005_px() {
        let w = 240;
        let h = 180;
        let truth = vec![
            (62.37, 54.82, 180.0),
            (145.63, 71.24, 150.0),
            (98.15, 132.48, 120.0),
            (184.91, 122.11, 140.0),
        ];
        let hot = vec![(40, 40), (110, 90), (190, 50)];
        let img = render_star_field(w, h, &truth, &hot);

        let detected = detect_guide_stars_u8(&img, w, h, &StarDetectConfig::default());
        assert_eq!(detected.len(), truth.len(), "hot pixels must be rejected and all real stars found");

        for &(tx, ty, _) in &truth {
            let m = detected
                .iter()
                .min_by(|a, b| {
                    let da = (a.x - tx).hypot(a.y - ty);
                    let db = (b.x - tx).hypot(b.y - ty);
                    da.total_cmp(&db)
                })
                .unwrap();
            let err = (m.x - tx).hypot(m.y - ty);
            assert!(err < 0.06, "centroid error too large: {err:.4} px for ({tx}, {ty})");
        }
    }

    #[test]
    fn closed_loop_multistar_guiding_and_field_derotator_on_tilted_dobsonian() {
        // Simulate a 37°-rotated, mirror-flipped OAG guide camera (2.0"/px scale) on a 4.5° tilted Dobsonian
        // WITH periodic worm/belt error (+/- 12") AND continuous Alt-Az field rotation + Axis 2 Derotator!
        let w = 320;
        let h = 240;
        let arcsec_per_px = 2.0_f64;
        let px_per_deg = 3600.0 / arcsec_per_px; // 1800 px/deg
        let cam_rot = 37.0_f64.to_radians();
        let parity = -1.0_f64; // Mirrored OAG prism!

        let mount_to_px = |d_az_deg: f64, d_alt_deg: f64| -> (f64, f64) {
            let u = d_az_deg * px_per_deg;
            let v = parity * d_alt_deg * px_per_deg;
            (
                u * cam_rot.cos() - v * cam_rot.sin(),
                u * cam_rot.sin() + v * cam_rot.cos(),
            )
        };

        // 1. Auto-calibrate guide camera from 0.02° Az & Alt nudges
        let cal = calibrate_guide_camera(
            0.02,
            mount_to_px(0.02, 0.0),
            0.02,
            mount_to_px(0.0, 0.02),
        )
        .unwrap();
        assert!((cal.arcsec_per_px - arcsec_per_px).abs() < 0.02);
        assert!(cal.mirrored_parity);

        // 2. Setup tilted Dobsonian + Axis 2 Field Derotator on MockMcu
        let obs = ObserverLocation::default();
        let mut utc = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();
        let tilt = 4.5_f64.to_radians();
        let true_up = Vector3::new(tilt.sin() * 0.7, tilt.sin() * 0.714, tilt.cos()).normalize();
        let az_spd = 3180.0;
        let alt_spd = 2640.0;
        let rot_spd = 800.0;

        let mount_cal = MountCalibration {
            calibrated: true,
            az_steps_per_deg: az_spd * 0.992, // slight 0.8% residual rate error that guider must absorb!
            alt_steps_per_deg: alt_spd * 1.008,
            az_polarity: 1.0,
            alt_polarity: -1.0,
            az_backlash_steps: 0.0,
            alt_backlash_steps: 0.0,
            mount_up_enu: [true_up.x, true_up.y, true_up.z],
            base_tilt_deg: 4.5,
            axis_orthogonality_deg: 90.0,
        };
        let mut gcfg = GotoConfig::default();
        gcfg.derotator_steps_per_deg = rot_spd;
        let mut ctrl = MountController::new(obs, mount_cal, gcfg);

        let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
            max_vel_sps: [40_000.0; MAX_AXES],
            max_accel_sps2: [80_000.0; MAX_AXES],
            backlash_steps: [0.0; MAX_AXES],
        })));
        let mut transport = MockTransport::new(Arc::clone(&mcu));
        transport
            .send_command(Command::EnableAxes { enable_mask: 0b0111 }) // Az + Alt + Derotator!
            .unwrap();

        let target = EquatorialCoord::new(83.82, -5.39);
        // Start centered on M42 -> transitions directly into Tracking
        ctrl.start_goto(target, Some(target), utc, &mut transport).unwrap();
        assert_eq!(ctrl.status().phase, stardrive_mount::GotoPhase::Tracking);

        // Reference constellation of 6 stars in OAG frame
        let base_stars = vec![
            (80.0, 65.0, 170.0),
            (235.0, 72.0, 155.0),
            (165.0, 118.0, 190.0),
            (92.0, 178.0, 145.0),
            (228.0, 185.0, 160.0),
            (150.0, 52.0, 130.0),
        ];

        let mut guider = AutoGuider::new(GuiderConfig::default(), cal, w, h);
        let init_frame = render_star_field(w, h, &base_stars, &[(40, 40), (275, 190)]);
        assert_eq!(guider.lock_from_frame_u8(&init_frame, w, h), 6);

        // Track for 30 seconds at 2 Hz guide cadence with periodic gear error + uncompensated field rotation drift!
        let (init_az, init_alt) = stardrive_mount::kinematics::enu_to_mount_az_alt(
            stardrive_mount::kinematics::eq_to_enu(target, &obs, utc),
            true_up,
        );
        let mut true_rot_err_deg = 0.0_f64;
        let dt_s = 0.5;
        let mut last_tel = None;

        for step in 0..60 {
            let t_s = step as f64 * dt_s;
            let (tgt_az, tgt_alt) = stardrive_mount::kinematics::enu_to_mount_az_alt(
                stardrive_mount::kinematics::eq_to_enu(target, &obs, utc),
                true_up,
            );
            let pe_az_deg = (10.0 / 3600.0) * (t_s * 0.10).sin(); // +/- 10" (20" p-p) 62s periodic belt/worm error!
            let (cur_az, cur_alt, cur_rot_deg) = {
                let m = mcu.lock().unwrap();
                (
                    init_az + m.physical_output_steps(0) / az_spd + pe_az_deg,
                    init_alt - m.physical_output_steps(1) / alt_spd,
                    m.physical_output_steps(2) / rot_spd,
                )
            };
            let err_az = cur_az - tgt_az;
            let err_alt = cur_alt - tgt_alt;

            // Simulate slight unmodeled rotator rate error (+0.008 deg/s) that optical multi-star guiding cancels!
            let true_sky_rot = ctrl
                .status()
                .tracking_rates
                .map(|r| r.field_rot_deg_per_sec)
                .unwrap_or(0.0)
                * t_s
                + 0.008 * t_s;
            true_rot_err_deg = cur_rot_deg - true_sky_rot;

            let (dx_px, dy_px) = mount_to_px(err_az, err_alt);
            let theta = (parity * true_rot_err_deg).to_radians();
            let (fcx, fcy) = (w as f64 * 0.5, h as f64 * 0.5);
            let shifted: Vec<(f64, f64, f64)> = base_stars
                .iter()
                .map(|&(sx, sy, amp)| {
                    let ox = sx - fcx;
                    let oy = sy - fcy;
                    let rx = fcx + ox * theta.cos() - oy * theta.sin() + dx_px;
                    let ry = fcy + ox * theta.sin() + oy * theta.cos() + dy_px;
                    (rx, ry, amp)
                })
                .collect();

            let frame = render_star_field(w, h, &shifted, &[(40, 40)]);
            let tel = guider.process_frame_u8(&frame, w, h, dt_s);
            ctrl.tick_tracking(utc, tel.trim, &mut transport).unwrap();
            last_tel = Some(tel);

            // Step simulated MCU hardware at 200ms sub-ticks (keeping StrictFast 350ms watchdog happy!)
            for _ in 0..2 {
                mcu.lock().unwrap().step_time(0.25);
                utc += Duration::milliseconds(250);
                ctrl.tick_tracking(utc, guider.last_telemetry().unwrap().trim, &mut transport).unwrap();
            }
        }

        let tel = last_tel.unwrap();
        assert_eq!(tel.state, GuiderState::LockedGuiding);
        assert_eq!(tel.locked_stars, 6);
        assert!(
            tel.rms_total_arcsec < 1.5,
            "Closed-loop multi-star guiding RMS too high: {:.2}\" (Az {:.2}\", Alt {:.2}\")",
            tel.rms_total_arcsec,
            tel.rms_az_arcsec,
            tel.rms_alt_arcsec
        );
        assert!(
            true_rot_err_deg.abs() < 0.08,
            "Field derotator optical error too high: {true_rot_err_deg:.4}°"
        );
    }
}
