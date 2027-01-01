//! StarDrive High-Speed Optical Drone Tracker (`stardrive-drone`)
//!
//! Designed for low-inertia 24V Az/El stepper gimbals (TMC5160 / TMC2209 in spreadCycle)
//! driven by a Raspberry Pi / Linux SBC CV pipeline at 30–60 Hz.
//!
//! Sized for fast aerial targets up to a DJI Avata 2 in full Manual mode (27 m/s @ 50 yards ≈ 34°/s)
//! using a world-velocity estimator (Alpha-Beta filter) + Feed-Forward + PD velocity control loop
//! streaming low-latency `SET_VELOCITY` commands over the exact same `stardrive-proto` MCU link.

use anyhow::Result;
use serde::{Deserialize, Serialize};
use stardrive_proto::{Command, McuTransport, WatchdogMode, MAX_AXES};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DroneTrackerConfig {
    /// Camera horizontal & vertical field of view in degrees (e.g. 24° x 18° tele, or 55° x 41° wide).
    pub camera_hfov_deg: f64,
    pub camera_vfov_deg: f64,
    /// Gimbal mechanical gearing (e.g. 5:1 belt on 200-step motor @ 32× microstep = 88.89 steps/deg).
    pub az_steps_per_deg: f64,
    pub alt_steps_per_deg: f64,
    pub az_polarity: f64,
    pub alt_polarity: f64,
    /// Maximum tracking velocity in deg/sec (default `90.0°/s` gives >2.5× headroom over Avata 2!).
    pub max_vel_dps: f64,
    /// Proportional centering gain (1/s): how aggressively pixel error drives corrective velocity.
    pub kp: f64,
    /// Derivative damping gain (s): damps overshoot on sharp drone turns.
    pub kd: f64,
    /// Feed-forward velocity gain (`0.85..1.0`): matches target's estimated angular velocity cleanly!
    pub k_ff: f64,
    /// Alpha-Beta target velocity smoothing factor (`0.15..0.50`).
    pub vel_alpha: f64,
    /// Center deadband in degrees to prevent micro-chatter when dead-centered.
    pub deadband_deg: f64,
    /// Maximum seconds to coast predicted velocity during brief occlusions (trees/poles).
    pub max_coast_s: f64,
}

impl Default for DroneTrackerConfig {
    fn default() -> Self {
        Self {
            camera_hfov_deg: 32.0,
            camera_vfov_deg: 18.0,
            az_steps_per_deg: 88.8889,  // 200 * 32 * 5 / 360 (5:1 GT2 belt)
            alt_steps_per_deg: 88.8889,
            az_polarity: 1.0,
            alt_polarity: 1.0,
            max_vel_dps: 90.0,
            kp: 6.5,
            kd: 0.12,
            k_ff: 0.95,
            vel_alpha: 0.35,
            deadband_deg: 0.08,
            max_coast_s: 0.30,
        }
    }
}

/// One CV detection frame from the Raspberry Pi detector (YOLO / motion blob / optical flow).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct DroneDetection {
    /// Horizontal offset from image center in `[-1.0, +1.0]` (`+1.0` = right edge / +Az).
    pub norm_x: f64,
    /// Vertical offset from image center in `[-1.0, +1.0]` (`+1.0` = top edge / +Alt).
    pub norm_y: f64,
    /// Detector confidence (`0.0..1.0`).
    pub confidence: f64,
    /// Monotonic frame timestamp in seconds.
    pub timestamp_s: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct DroneTrackTelemetry {
    pub locked: bool,
    pub coasting: bool,
    pub err_az_deg: f64,
    pub err_alt_deg: f64,
    pub est_target_az_dps: f64,
    pub est_target_alt_dps: f64,
    pub cmd_az_dps: f64,
    pub cmd_alt_dps: f64,
}

pub struct DroneTrackerController {
    pub config: DroneTrackerConfig,
    last_ts_s: Option<f64>,
    last_det_ts_s: Option<f64>,
    prev_err_az: f64,
    prev_err_alt: f64,
    est_target_az_dps: f64,
    est_target_alt_dps: f64,
    last_cmd_az_dps: f64,
    last_cmd_alt_dps: f64,
}

impl DroneTrackerController {
    pub fn new(config: DroneTrackerConfig) -> Self {
        Self {
            config,
            last_ts_s: None,
            last_det_ts_s: None,
            prev_err_az: 0.0,
            prev_err_alt: 0.0,
            est_target_az_dps: 0.0,
            est_target_alt_dps: 0.0,
            last_cmd_az_dps: 0.0,
            last_cmd_alt_dps: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.last_ts_s = None;
        self.last_det_ts_s = None;
        self.prev_err_az = 0.0;
        self.prev_err_alt = 0.0;
        self.est_target_az_dps = 0.0;
        self.est_target_alt_dps = 0.0;
        self.last_cmd_az_dps = 0.0;
        self.last_cmd_alt_dps = 0.0;
    }

    /// Process one CV tick (30–60 Hz) with an optional `DroneDetection` and stream velocity to MCU.
    pub fn step(
        &mut self,
        now_s: f64,
        detection: Option<DroneDetection>,
        mcu: &mut dyn McuTransport,
    ) -> Result<DroneTrackTelemetry> {
        let dt = self
            .last_ts_s
            .map(|prev| (now_s - prev).clamp(0.004, 0.25))
            .unwrap_or(1.0 / 60.0);
        self.last_ts_s = Some(now_s);

        let (locked, coasting, err_az, err_alt, cmd_az, cmd_alt) = if let Some(det) = detection {
            let e_az = det.norm_x * (self.config.camera_hfov_deg * 0.5);
            let e_alt = det.norm_y * (self.config.camera_vfov_deg * 0.5);

            // Instantaneous rate of change of pixel error
            let de_az = if self.last_det_ts_s.is_some() {
                (e_az - self.prev_err_az) / dt
            } else {
                0.0
            };
            let de_alt = if self.last_det_ts_s.is_some() {
                (e_alt - self.prev_err_alt) / dt
            } else {
                0.0
            };

            // World target angular velocity = gimbal velocity + error derivative!
            let meas_v_az = self.last_cmd_az_dps + de_az;
            let meas_v_alt = self.last_cmd_alt_dps + de_alt;
            let a = self.config.vel_alpha.clamp(0.05, 0.9);
            if self.last_det_ts_s.is_some() {
                self.est_target_az_dps = (1.0 - a) * self.est_target_az_dps + a * meas_v_az;
                self.est_target_alt_dps = (1.0 - a) * self.est_target_alt_dps + a * meas_v_alt;
            }

            self.prev_err_az = e_az;
            self.prev_err_alt = e_alt;
            self.last_det_ts_s = Some(now_s);

            let eff_az = if e_az.abs() < self.config.deadband_deg { 0.0 } else { e_az };
            let eff_alt = if e_alt.abs() < self.config.deadband_deg { 0.0 } else { e_alt };

            let v_az = self.config.k_ff * self.est_target_az_dps
                + self.config.kp * eff_az
                + self.config.kd * de_az;
            let v_alt = self.config.k_ff * self.est_target_alt_dps
                + self.config.kp * eff_alt
                + self.config.kd * de_alt;

            (
                true,
                false,
                e_az,
                e_alt,
                v_az.clamp(-self.config.max_vel_dps, self.config.max_vel_dps),
                v_alt.clamp(-self.config.max_vel_dps, self.config.max_vel_dps),
            )
        } else if let Some(last_det) = self.last_det_ts_s {
            let lost_s = now_s - last_det;
            if lost_s <= self.config.max_coast_s {
                // Brief occlusion: coast smoothly with gentle decay
                let decay = (1.0 - lost_s / self.config.max_coast_s).clamp(0.0, 1.0);
                (
                    false,
                    true,
                    0.0,
                    0.0,
                    (self.est_target_az_dps * decay).clamp(-self.config.max_vel_dps, self.config.max_vel_dps),
                    (self.est_target_alt_dps * decay).clamp(-self.config.max_vel_dps, self.config.max_vel_dps),
                )
            } else {
                self.est_target_az_dps *= 0.8;
                self.est_target_alt_dps *= 0.8;
                (false, false, 0.0, 0.0, 0.0, 0.0)
            }
        } else {
            (false, false, 0.0, 0.0, 0.0, 0.0)
        };

        self.last_cmd_az_dps = cmd_az;
        self.last_cmd_alt_dps = cmd_alt;

        let mut vel_sps = [0.0; MAX_AXES];
        vel_sps[0] = cmd_az * self.config.az_steps_per_deg * self.config.az_polarity;
        vel_sps[1] = cmd_alt * self.config.alt_steps_per_deg * self.config.alt_polarity;

        mcu.send_command(Command::SetVelocity {
            watchdog: WatchdogMode::StrictFast,
            vel_sps,
        })?;

        Ok(DroneTrackTelemetry {
            locked,
            coasting,
            err_az_deg: err_az,
            err_alt_deg: err_alt,
            est_target_az_dps: self.est_target_az_dps,
            est_target_alt_dps: self.est_target_alt_dps,
            cmd_az_dps: cmd_az,
            cmd_alt_dps: cmd_alt,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use stardrive_proto::transport::MockTransport;
    use stardrive_proto::{MockMcu, MockMcuConfig};
    use std::sync::{Arc, Mutex};

    #[test]
    fn tracks_dji_avata2_27ms_flyby_at_50_yards_within_1_degree() {
        let cfg = DroneTrackerConfig::default();
        let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
            // 5:1 belt @ 32x microstep (~88.9 steps/deg): 90 deg/s = 8000 steps/s, 250 deg/s^2 = 22,222 steps/s^2
            max_vel_sps: [12_000.0; MAX_AXES],
            max_accel_sps2: [30_000.0; MAX_AXES],
            backlash_steps: [0.0; MAX_AXES],
        })));
        let mut transport = MockTransport::new(Arc::clone(&mcu));
        transport
            .send_command(Command::EnableAxes { enable_mask: 0b0011 })
            .unwrap();

        let mut tracker = DroneTrackerController::new(cfg.clone());

        // DJI Avata 2 flying full manual (27 m/s = 60 mph!) perpendicular at 50 yards (45.72 m),
        // climbing gently at +4 m/s!
        let min_range_m = 45.72;
        let speed_mps = 27.0;
        let climb_mps = 4.0;
        let dt = 1.0 / 60.0;

        // Start gimbal aimed near initial drone position (x = -40m, y = 45.72m, z = 12m)
        let drone_angles = |t: f64| -> (f64, f64) {
            let x = -40.0 + speed_mps * t;
            let y = min_range_m;
            let z = 12.0 + climb_mps * t;
            let az = x.atan2(y).to_degrees();
            let alt = z.atan2((x * x + y * y).sqrt()).to_degrees();
            (az, alt)
        };
        let (init_az, init_alt) = drone_angles(0.0);

        let mut sq_err_sum = 0.0;
        let mut samples = 0usize;
        let mut peak_vel_dps = 0.0f64;

        for frame in 0..180 {
            let t = frame as f64 * dt;
            let (d_az, d_alt) = drone_angles(t);

            let (g_az, g_alt) = {
                let m = mcu.lock().unwrap();
                (
                    init_az + m.physical_output_steps(0) / cfg.az_steps_per_deg,
                    init_alt + m.physical_output_steps(1) / cfg.alt_steps_per_deg,
                )
            };

            let err_az = d_az - g_az;
            let err_alt = d_alt - g_alt;
            let norm_x = err_az / (cfg.camera_hfov_deg * 0.5);
            let norm_y = err_alt / (cfg.camera_vfov_deg * 0.5);

            // Brief 3-frame branch occlusion at frame 90..93
            let det = if (90..93).contains(&frame) || norm_x.abs() > 1.0 || norm_y.abs() > 1.0 {
                None
            } else {
                Some(DroneDetection {
                    norm_x,
                    norm_y,
                    confidence: 0.95,
                    timestamp_s: t,
                })
            };

            let tel = tracker.step(t, det, &mut transport).unwrap();
            peak_vel_dps = peak_vel_dps.max(tel.cmd_az_dps.abs());

            if frame >= 20 {
                sq_err_sum += err_az * err_az + err_alt * err_alt;
                samples += 1;
            }
            mcu.lock().unwrap().step_time(dt);
        }

        let rms_deg = (sq_err_sum / samples as f64).sqrt();
        assert!(
            peak_vel_dps > 30.0,
            "Expected >= 30 deg/s peak flyby rate, got {peak_vel_dps:.1}"
        );
        assert!(
            rms_deg < 1.0,
            "Avata 2 tracking RMS error too high: {rms_deg:.3}° (peak_vel={peak_vel_dps:.1}°/s)"
        );
    }
}
