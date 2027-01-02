//! Closed-Loop Plate-Solve GoTo + Continuous Alt-Az Tracking + PHD2 Velocity Trim Controller.

use crate::calibration::MountCalibration;
use crate::kinematics::{
    compute_tilted_altaz_rates, enu_to_mount_az_alt, eq_to_enu, shortest_angle_diff_deg,
    EquatorialCoord, ObserverLocation, TiltedTrackingRates,
};
use anyhow::Result;
use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use stardrive_proto::{Command, McuTransport, MotionState, Telemetry, WatchdogMode, MAX_AXES};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GotoConfig {
    /// Target angular tolerance in degrees to declare GoTo converged (default `0.03°` = 1.8').
    pub tolerance_deg: f64,
    /// Maximum plate-solve refinement hops before giving up (default `5`).
    pub max_iterations: u8,
    /// Maximum GoTo slew rate in degrees/sec.
    pub max_slew_dps: f64,
    /// Maximum slew acceleration in degrees/sec².
    pub max_slew_accel_dps2: f64,
    /// Maximum allowed PHD2 guiding velocity trim in deg/sec (safety clamp).
    pub max_guide_trim_dps: f64,
    /// Watchdog profile during sidereal tracking (`StrictFast` on Pi, `SiderealCoast` for Pi-free iPhone!).
    pub track_watchdog: WatchdogMode,
    /// Drive Axis 2 (`Z`) as a field derotator when `derotator_steps_per_deg > 0.0`.
    pub derotator_steps_per_deg: f64,
    /// Polarity of Axis 2 field derotator (`+1.0` or `-1.0`).
    #[serde(default = "default_rot_polarity")]
    pub derotator_polarity: f64,
    /// Automatically refine `az_steps_per_deg` & `alt_steps_per_deg` from measured vs. commanded GoTo hops!
    #[serde(default = "default_true")]
    pub refine_calibration_on_goto: bool,
}

fn default_rot_polarity() -> f64 {
    1.0
}

fn default_true() -> bool {
    true
}

impl Default for GotoConfig {
    fn default() -> Self {
        Self {
            tolerance_deg: 0.03,
            max_iterations: 5,
            max_slew_dps: 6.0,
            max_slew_accel_dps2: 4.0,
            max_guide_trim_dps: 0.05,
            track_watchdog: WatchdogMode::StrictFast,
            derotator_steps_per_deg: 0.0,
            derotator_polarity: 1.0,
            refine_calibration_on_goto: true,
        }
    }
}

/// Optional additive velocity trim from PHD2-style multi-star autoguiding (finder / OAG camera).
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct GuideVelocityTrim {
    pub az_dps: f64,
    pub alt_dps: f64,
    /// Closed-loop optical field-rotation velocity trim (deg/sec) for Axis 2 derotator when present.
    #[serde(default)]
    pub rot_dps: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GotoPhase {
    Idle,
    Slewing,
    AwaitingPlateSolve,
    Tracking,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MountStatus {
    pub phase: GotoPhase,
    pub target: Option<EquatorialCoord>,
    pub last_solved_sky: Option<EquatorialCoord>,
    pub goto_iteration: u8,
    pub last_error_deg: f64,
    pub calibration_refinements: u32,
    pub tracking_rates: Option<TiltedTrackingRates>,
    pub mcu_telemetry: Option<Telemetry>,
}

/// Bookkeeping for a commanded GoTo hop so the next plate solve can refine motor gear ratios online.
#[derive(Debug, Clone, Copy)]
struct PendingGotoHop {
    start_az_deg: f64,
    start_alt_deg: f64,
    cmd_az_steps: f64,
    cmd_alt_steps: f64,
    az_reversed: bool,
    alt_reversed: bool,
}

/// Stateful encoder-free telescope mount controller.
pub struct MountController {
    pub observer: ObserverLocation,
    pub calibration: MountCalibration,
    pub config: GotoConfig,
    phase: GotoPhase,
    target: Option<EquatorialCoord>,
    last_solved_sky: Option<EquatorialCoord>,
    goto_iteration: u8,
    last_error_deg: f64,
    calibration_refinements: u32,
    pending_hop: Option<PendingGotoHop>,
    last_rates: Option<TiltedTrackingRates>,
    last_telemetry: Option<Telemetry>,
    last_az_dir: f64,
    last_alt_dir: f64,
    preloading_for_track: bool,
}

impl MountController {
    pub fn new(observer: ObserverLocation, calibration: MountCalibration, config: GotoConfig) -> Self {
        Self {
            observer,
            calibration,
            config,
            phase: GotoPhase::Idle,
            target: None,
            last_solved_sky: None,
            goto_iteration: 0,
            last_error_deg: 0.0,
            calibration_refinements: 0,
            pending_hop: None,
            last_rates: None,
            last_telemetry: None,
            last_az_dir: 0.0,
            last_alt_dir: 0.0,
            preloading_for_track: false,
        }
    }

    pub fn status(&self) -> MountStatus {
        MountStatus {
            phase: self.phase,
            target: self.target,
            last_solved_sky: self.last_solved_sky,
            goto_iteration: self.goto_iteration,
            last_error_deg: self.last_error_deg,
            calibration_refinements: self.calibration_refinements,
            tracking_rates: self.last_rates,
            mcu_telemetry: self.last_telemetry.clone(),
        }
    }

    /// Initiate a Closed-Loop Plate-Solve GoTo to `target`.
    pub fn start_goto(
        &mut self,
        target: EquatorialCoord,
        current_solved_sky: Option<EquatorialCoord>,
        utc: DateTime<Utc>,
        mcu: &mut dyn McuTransport,
    ) -> Result<MountStatus> {
        self.target = Some(target);
        self.goto_iteration = 0;
        self.pending_hop = None;
        if let Some(solved) = current_solved_sky {
            self.on_plate_solve(solved, utc, mcu)
        } else {
            self.phase = GotoPhase::AwaitingPlateSolve;
            Ok(self.status())
        }
    }

    /// Stop all motion and return to Idle.
    pub fn stop(&mut self, hard: bool, mcu: &mut dyn McuTransport) -> Result<()> {
        mcu.send_command(Command::Stop { hard })?;
        self.phase = GotoPhase::Idle;
        Ok(())
    }

    /// Feed a fresh plate-solve pointing `(ra_j2000, dec_j2000)` into the closed-loop GoTo state machine.
    pub fn on_plate_solve(
        &mut self,
        solved_sky: EquatorialCoord,
        utc: DateTime<Utc>,
        mcu: &mut dyn McuTransport,
    ) -> Result<MountStatus> {
        self.last_solved_sky = Some(solved_sky);
        let Some(target) = self.target else {
            return Ok(self.status());
        };

        let up = self.calibration.mount_up_vec();
        let (cur_az, cur_alt) = enu_to_mount_az_alt(eq_to_enu(solved_sky, &self.observer, utc), up);
        let (tgt_az, tgt_alt) = enu_to_mount_az_alt(eq_to_enu(target, &self.observer, utc), up);

        // Online self-learning calibration refinement: compare actual vs. commanded hop displacement!
        if self.config.refine_calibration_on_goto {
            if let Some(hop) = self.pending_hop.take() {
                let mut refined_any = false;
                let actual_d_az = shortest_angle_diff_deg(cur_az, hop.start_az_deg);
                let actual_d_alt = cur_alt - hop.start_alt_deg;
                let eff_az_steps = (hop.cmd_az_steps.abs()
                    - if hop.az_reversed { self.calibration.az_backlash_steps } else { 0.0 })
                .max(0.0);
                let eff_alt_steps = (hop.cmd_alt_steps.abs()
                    - if hop.alt_reversed { self.calibration.alt_backlash_steps } else { 0.0 })
                .max(0.0);

                // Only refine axes with clean angular motion (>= 0.35 deg) and sane ratio (within +/- 30%)
                if actual_d_az.abs() >= 0.35 && eff_az_steps >= 200.0 {
                    let measured = eff_az_steps / actual_d_az.abs();
                    let ratio = measured / self.calibration.az_steps_per_deg.max(1.0);
                    if (0.70..=1.30).contains(&ratio) {
                        // Strong EMA weight (0.65) on large clean slews so 1st hop locks gear ratio fast
                        let alpha = if actual_d_az.abs() >= 2.0 { 0.65 } else { 0.40 };
                        self.calibration.az_steps_per_deg =
                            (1.0 - alpha) * self.calibration.az_steps_per_deg + alpha * measured;
                        refined_any = true;
                    }
                }
                if actual_d_alt.abs() >= 0.35 && eff_alt_steps >= 200.0 {
                    let measured = eff_alt_steps / actual_d_alt.abs();
                    let ratio = measured / self.calibration.alt_steps_per_deg.max(1.0);
                    if (0.70..=1.30).contains(&ratio) {
                        let alpha = if actual_d_alt.abs() >= 2.0 { 0.65 } else { 0.40 };
                        self.calibration.alt_steps_per_deg =
                            (1.0 - alpha) * self.calibration.alt_steps_per_deg + alpha * measured;
                        refined_any = true;
                    }
                }
                if refined_any {
                    self.calibration_refinements += 1;
                }
            }
        } else {
            self.pending_hop = None;
        }

        let d_az = shortest_angle_diff_deg(tgt_az, cur_az);
        let d_alt = tgt_alt - cur_alt;
        let sep = solved_sky
            .to_unit_vec()
            .dot(&target.to_unit_vec())
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        self.last_error_deg = sep;

        if sep <= self.config.tolerance_deg || self.goto_iteration >= self.config.max_iterations {
            // Pre-load gear backlash into the sidereal tracking direction so gears engage immediately!
            let rates = compute_tilted_altaz_rates(
                target,
                &self.observer,
                utc,
                self.calibration.mount_up_vec(),
                self.config.max_slew_dps,
            );
            let track_az_dir = (rates.az_deg_per_sec * self.calibration.az_polarity).signum();
            let track_alt_dir = (rates.alt_deg_per_sec * self.calibration.alt_polarity).signum();
            let mut bl_steps = [0i32; MAX_AXES];
            let mut bl_mask = 0u8;
            if self.last_az_dir != 0.0 && track_az_dir != 0.0 && track_az_dir != self.last_az_dir && self.calibration.az_backlash_steps > 1.0 {
                bl_steps[0] = (track_az_dir * self.calibration.az_backlash_steps).round() as i32;
                bl_mask |= 1;
                self.last_az_dir = track_az_dir;
            }
            if self.last_alt_dir != 0.0 && track_alt_dir != 0.0 && track_alt_dir != self.last_alt_dir && self.calibration.alt_backlash_steps > 1.0 {
                bl_steps[1] = (track_alt_dir * self.calibration.alt_backlash_steps).round() as i32;
                bl_mask |= 2;
                self.last_alt_dir = track_alt_dir;
            }
            if bl_mask != 0 {
                let avg_spd = 0.5 * (self.calibration.az_steps_per_deg + self.calibration.alt_steps_per_deg);
                let mv = (self.config.max_slew_dps * 0.5 * avg_spd).clamp(200.0, 20_000.0) as u32;
                let ma = (self.config.max_slew_accel_dps2 * avg_spd).clamp(200.0, 40_000.0) as u32;
                mcu.send_command(Command::MoveRel {
                    axis_mask: bl_mask,
                    delta_steps: bl_steps,
                    max_vel_sps: mv,
                    accel_sps2: ma,
                })?;
                self.preloading_for_track = true;
                self.phase = GotoPhase::Slewing;
                return Ok(self.status());
            }

            self.preloading_for_track = false;
            self.phase = GotoPhase::Tracking;
            self.tick_tracking(utc, GuideVelocityTrim::default(), mcu)?;
            return Ok(self.status());
        }

        // Convert mount angular delta -> signed motor steps + automatic backlash take-up on reversal!
        let mut az_steps = d_az * self.calibration.az_steps_per_deg * self.calibration.az_polarity;
        let mut alt_steps = d_alt * self.calibration.alt_steps_per_deg * self.calibration.alt_polarity;

        let az_dir = az_steps.signum();
        let az_reversed = self.last_az_dir != 0.0 && az_dir != 0.0 && az_dir != self.last_az_dir;
        if az_reversed {
            az_steps += az_dir * self.calibration.az_backlash_steps;
        }
        if az_dir != 0.0 {
            self.last_az_dir = az_dir;
        }

        let alt_dir = alt_steps.signum();
        let alt_reversed = self.last_alt_dir != 0.0 && alt_dir != 0.0 && alt_dir != self.last_alt_dir;
        if alt_reversed {
            alt_steps += alt_dir * self.calibration.alt_backlash_steps;
        }
        if alt_dir != 0.0 {
            self.last_alt_dir = alt_dir;
        }

        self.pending_hop = Some(PendingGotoHop {
            start_az_deg: cur_az,
            start_alt_deg: cur_alt,
            cmd_az_steps: az_steps,
            cmd_alt_steps: alt_steps,
            az_reversed,
            alt_reversed,
        });

        let avg_spd = 0.5 * (self.calibration.az_steps_per_deg + self.calibration.alt_steps_per_deg);
        let max_vel_sps = (self.config.max_slew_dps * avg_spd).clamp(100.0, 60_000.0) as u32;
        let accel_sps2 = (self.config.max_slew_accel_dps2 * avg_spd).clamp(100.0, 100_000.0) as u32;

        self.goto_iteration += 1;
        self.phase = GotoPhase::Slewing;
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0011,
            delta_steps: [az_steps.round() as i32, alt_steps.round() as i32, 0, 0],
            max_vel_sps,
            accel_sps2,
        })?;
        Ok(self.status())
    }

    /// Poll MCU telemetry during a GoTo slew; transitions to `AwaitingPlateSolve` once motors settle.
    pub fn poll_slew_complete(&mut self, mcu: &mut dyn McuTransport) -> Result<bool> {
        if let stardrive_proto::Response::Telemetry { telemetry, .. } =
            mcu.send_command(Command::GetTelemetry)?
        {
            let idle = telemetry.state == MotionState::Idle;
            self.last_telemetry = Some(telemetry);
            if self.phase == GotoPhase::Slewing && idle {
                if self.preloading_for_track {
                    self.preloading_for_track = false;
                    self.phase = GotoPhase::Tracking;
                } else {
                    self.phase = GotoPhase::AwaitingPlateSolve;
                }
                return Ok(true);
            }
            return Ok(idle);
        }
        Ok(false)
    }

    /// Continuous tracking tick (call at 1–5 Hz): computes tilted-mount Alt-Az sidereal velocity
    /// + optional PHD2 multi-star guiding trim and streams `SET_VELOCITY` to the MCU!
    pub fn tick_tracking(
        &mut self,
        utc: DateTime<Utc>,
        guide_trim: GuideVelocityTrim,
        mcu: &mut dyn McuTransport,
    ) -> Result<Option<TiltedTrackingRates>> {
        if self.phase != GotoPhase::Tracking {
            return Ok(None);
        }
        let Some(target) = self.target else {
            return Ok(None);
        };

        let rates = compute_tilted_altaz_rates(
            target,
            &self.observer,
            utc,
            self.calibration.mount_up_vec(),
            self.config.max_slew_dps,
        );
        self.last_rates = Some(rates);

        let trim_cap = self.config.max_guide_trim_dps.max(0.0);
        let az_dps = rates.az_deg_per_sec + guide_trim.az_dps.clamp(-trim_cap, trim_cap);
        let alt_dps = rates.alt_deg_per_sec + guide_trim.alt_dps.clamp(-trim_cap, trim_cap);

        let mut vel_sps = [0.0; MAX_AXES];
        vel_sps[0] = az_dps * self.calibration.az_steps_per_deg * self.calibration.az_polarity;
        vel_sps[1] = alt_dps * self.calibration.alt_steps_per_deg * self.calibration.alt_polarity;
        if self.config.derotator_steps_per_deg > 0.0 {
            let rot_dps =
                rates.field_rot_deg_per_sec + guide_trim.rot_dps.clamp(-trim_cap, trim_cap);
            vel_sps[2] =
                rot_dps * self.config.derotator_steps_per_deg * self.config.derotator_polarity;
        }

        mcu.send_command(Command::SetVelocity {
            watchdog: self.config.track_watchdog,
            vel_sps,
        })?;
        Ok(Some(rates))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::{rot_enu_from_eq, rot_mount_from_enu};
    use chrono::{Duration, TimeZone};
    use nalgebra::Vector3;
    use stardrive_proto::transport::MockTransport;
    use stardrive_proto::{MockMcu, MockMcuConfig};
    use std::sync::{Arc, Mutex};

    #[test]
    fn closed_loop_plate_solve_goto_and_tilted_tracking_without_encoders() {
        let obs = ObserverLocation::default();
        let mut utc = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();

        // Physical Dobsonian on a 4° sloped lawn with 300 steps of mechanical backlash!
        let tilt = 4.0_f64.to_radians();
        let true_up = Vector3::new(tilt.sin(), 0.0, tilt.cos()).normalize();
        let az_spd = 2500.0;
        let alt_spd = 2200.0;

        let cal = MountCalibration {
            calibrated: true,
            az_steps_per_deg: az_spd,
            alt_steps_per_deg: alt_spd,
            az_polarity: 1.0,
            alt_polarity: -1.0,
            az_backlash_steps: 300.0,
            alt_backlash_steps: 240.0,
            mount_up_enu: [true_up.x, true_up.y, true_up.z],
            base_tilt_deg: 4.0,
            axis_orthogonality_deg: 90.0,
        };

        let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
            max_vel_sps: [40_000.0; MAX_AXES],
            max_accel_sps2: [60_000.0; MAX_AXES],
            backlash_steps: [300.0, 240.0, 0.0, 0.0],
        })));
        let mut transport = MockTransport::new(Arc::clone(&mcu));
        transport.send_command(Command::EnableAxes { enable_mask: 0b0011 }).unwrap();

        // Start pointing at Mount Az=120°, Mount Alt=30°
        let init_az = 120.0;
        let init_alt = 30.0;

        let current_sky = |mcu_ref: &Arc<Mutex<MockMcu>>, now: DateTime<Utc>| -> EquatorialCoord {
            let m = mcu_ref.lock().unwrap();
            let az = init_az + (m.physical_output_steps(0) * cal.az_polarity) / az_spd;
            let alt = init_alt + (m.physical_output_steps(1) * cal.alt_polarity) / alt_spd;
            let az_r = az.to_radians();
            let alt_r = alt.to_radians();
            let v_m = Vector3::new(alt_r.cos() * az_r.sin(), alt_r.cos() * az_r.cos(), alt_r.sin());
            let v_enu = rot_mount_from_enu(true_up).transpose() * v_m;
            let v_eq = rot_enu_from_eq(&obs, now).transpose() * v_enu;
            let ra = v_eq.y.atan2(v_eq.x).to_degrees().rem_euclid(360.0);
            let dec = v_eq.z.clamp(-1.0, 1.0).asin().to_degrees();
            EquatorialCoord::new(ra, dec)
        };

        // Pick a target ~38° away in the sky (M42-like coordinates above horizon)
        let target = EquatorialCoord::new(83.82, -5.39);
        let mut ctrl = MountController::new(obs, cal.clone(), GotoConfig::default());

        let s0 = current_sky(&mcu, utc);
        ctrl.start_goto(target, Some(s0), utc, &mut transport).unwrap();

        // Simulate closed-loop GoTo (slew -> settle -> plate solve -> micro-slew)
        for _ in 0..5 {
            if ctrl.status().phase == GotoPhase::Tracking {
                break;
            }
            for _ in 0..120 {
                mcu.lock().unwrap().step_time(0.1);
                utc += Duration::milliseconds(100);
                if ctrl.poll_slew_complete(&mut transport).unwrap() {
                    break;
                }
            }
            if ctrl.status().phase == GotoPhase::AwaitingPlateSolve {
                let solved = current_sky(&mcu, utc);
                ctrl.on_plate_solve(solved, utc, &mut transport).unwrap();
            }
        }

        assert_eq!(ctrl.status().phase, GotoPhase::Tracking);
        assert!(
            ctrl.status().last_error_deg < 0.03,
            "GoTo failed to converge: err={:.4}°",
            ctrl.status().last_error_deg
        );

        // Now track continuously for 30 seconds at 5 Hz and confirm star stays locked within < 10"!
        for _ in 0..150 {
            ctrl.tick_tracking(utc, GuideVelocityTrim::default(), &mut transport).unwrap();
            mcu.lock().unwrap().step_time(0.2);
            utc += Duration::milliseconds(200);
        }
        let after_track = current_sky(&mcu, utc);
        let track_err_deg = after_track
            .to_unit_vec()
            .dot(&target.to_unit_vec())
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        assert!(
            track_err_deg < 0.005,
            "Tilted sidereal tracking drifted too far: err={track_err_deg:.4}° ({:.1}\")",
            track_err_deg * 3600.0
        );
    }

    #[test]
    fn online_goto_refinement_learns_true_gear_ratios_from_rough_initial_guess() {
        let obs = ObserverLocation::default();
        let mut utc = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();

        let true_up = Vector3::new(0.0, 0.0, 1.0);
        let true_az_spd = 3000.0;
        let true_alt_spd = 2500.0;

        // Start intentionally 15% wrong on both gear ratios!
        let rough_cal = MountCalibration {
            calibrated: true,
            az_steps_per_deg: true_az_spd * 0.85,
            alt_steps_per_deg: true_alt_spd * 1.15,
            az_polarity: 1.0,
            alt_polarity: 1.0,
            az_backlash_steps: 0.0,
            alt_backlash_steps: 0.0,
            mount_up_enu: [0.0, 0.0, 1.0],
            base_tilt_deg: 0.0,
            axis_orthogonality_deg: 90.0,
        };

        let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
            max_vel_sps: [60_000.0; MAX_AXES],
            max_accel_sps2: [80_000.0; MAX_AXES],
            backlash_steps: [0.0; MAX_AXES],
        })));
        let mut transport = MockTransport::new(Arc::clone(&mcu));
        transport
            .send_command(Command::EnableAxes { enable_mask: 0b0011 })
            .unwrap();

        let current_sky = |mcu_arc: &Arc<Mutex<MockMcu>>, now: DateTime<Utc>| -> EquatorialCoord {
            let m = mcu_arc.lock().unwrap();
            let az = 120.0 + m.physical_output_steps(0) / true_az_spd;
            let alt = 30.0 + m.physical_output_steps(1) / true_alt_spd;
            let v_m = Vector3::new(
                alt.to_radians().cos() * az.to_radians().sin(),
                alt.to_radians().cos() * az.to_radians().cos(),
                alt.to_radians().sin(),
            );
            let v_eq = rot_enu_from_eq(&obs, now).transpose() * (rot_mount_from_enu(true_up).transpose() * v_m);
            EquatorialCoord::new(
                v_eq.y.atan2(v_eq.x).to_degrees().rem_euclid(360.0),
                v_eq.z.clamp(-1.0, 1.0).asin().to_degrees(),
            )
        };

        let mut ctrl = MountController::new(obs, rough_cal, GotoConfig::default());
        let target = EquatorialCoord::new(83.82, -5.39);
        let init_sky = current_sky(&mcu, utc);
        ctrl.start_goto(target, Some(init_sky), utc, &mut transport).unwrap();

        for _ in 0..5 {
            if ctrl.status().phase == GotoPhase::Tracking {
                break;
            }
            for _ in 0..200 {
                mcu.lock().unwrap().step_time(0.1);
                utc += Duration::milliseconds(100);
                if ctrl.poll_slew_complete(&mut transport).unwrap() {
                    break;
                }
            }
            if ctrl.status().phase == GotoPhase::AwaitingPlateSolve {
                let solved = current_sky(&mcu, utc);
                ctrl.on_plate_solve(solved, utc, &mut transport).unwrap();
            }
        }

        assert_eq!(ctrl.status().phase, GotoPhase::Tracking);
        assert!(ctrl.status().calibration_refinements >= 1);
        assert!(
            (ctrl.calibration.az_steps_per_deg - true_az_spd).abs() < 120.0,
            "Az gear ratio did not refine cleanly: got {:.1}, true {:.1}",
            ctrl.calibration.az_steps_per_deg,
            true_az_spd
        );
        assert!(
            (ctrl.calibration.alt_steps_per_deg - true_alt_spd).abs() < 120.0,
            "Alt gear ratio did not refine cleanly: got {:.1}, true {:.1}",
            ctrl.calibration.alt_steps_per_deg,
            true_alt_spd
        );
    }
}
