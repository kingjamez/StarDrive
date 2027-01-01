//! 15-Second Encoder-Free 3D Plate-Solve Self-Calibration.
//!
//! Workflow:
//! 1. User enters only a ROUGH gear ratio guess (just so test moves stay safely near ~3°).
//! 2. Pre-load Azimuth (`+0.5°`) to clear backlash -> plate solve `R_az_start`.
//! 3. Move Azimuth `+N_az` steps -> plate solve `R_az_end`.
//! 4. (Optional) Move Azimuth `-N_az` steps -> plate solve `R_az_return` (measures exact backlash!).
//! 5. Pre-load Altitude (`+0.5°`) -> plate solve `R_alt_start`.
//! 6. Move Altitude `+N_alt` steps -> plate solve `R_alt_end`.
//! 7. (Optional) Move Altitude `-N_alt` steps -> plate solve `R_alt_return` (measures exact backlash!).
//!
//! From these 3D attitude matrices, we extract the exact axis-angle rotation quaternions in Local ENU:
//! - True `steps_per_deg` on BOTH axes (immune to cos(Alt) foreshortening and base tilt!)
//! - Motor direction polarity (`+1` or `-1`)
//! - Physical Azimuth shaft vector `mount_up_enu` (automatically compensates for un-level grass/driveway!)
//! - Per-axis mechanical backlash in microsteps!

use crate::kinematics::{rot_enu_from_eq, ObserverLocation};
use anyhow::{bail, Result};
use chrono::{DateTime, Utc};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

/// Complete solved calibration of an encoder-free Alt-Az (or tilted) stepper mount.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MountCalibration {
    pub calibrated: bool,
    /// True physical microsteps per degree of Azimuth rotation (always positive).
    pub az_steps_per_deg: f64,
    /// True physical microsteps per degree of Altitude rotation (always positive).
    pub alt_steps_per_deg: f64,
    /// `+1.0` if positive Azimuth motor steps increase Mount Azimuth (CW from above), else `-1.0`.
    pub az_polarity: f64,
    /// `+1.0` if positive Altitude motor steps raise the telescope tube, else `-1.0`.
    pub alt_polarity: f64,
    /// Measured Azimuth backlash in microsteps.
    pub az_backlash_steps: f64,
    /// Measured Altitude backlash in microsteps.
    pub alt_backlash_steps: f64,
    /// Physical Azimuth rotation axis in Local ENU (`[East, North, Up]`). `[0, 0, 1]` = perfectly level.
    pub mount_up_enu: [f64; 3],
    /// Measured base tilt angle away from true vertical Zenith in degrees.
    pub base_tilt_deg: f64,
    /// Angle between measured Az and Alt physical axes (ideally ~90.0°; checks orthogonality!).
    pub axis_orthogonality_deg: f64,
}

impl Default for MountCalibration {
    fn default() -> Self {
        Self {
            calibrated: false,
            az_steps_per_deg: 2000.0,
            alt_steps_per_deg: 2000.0,
            az_polarity: 1.0,
            alt_polarity: 1.0,
            az_backlash_steps: 0.0,
            alt_backlash_steps: 0.0,
            mount_up_enu: [0.0, 0.0, 1.0],
            base_tilt_deg: 0.0,
            axis_orthogonality_deg: 90.0,
        }
    }
}

impl MountCalibration {
    pub fn mount_up_vec(&self) -> Vector3<f64> {
        let v = Vector3::new(
            self.mount_up_enu[0],
            self.mount_up_enu[1],
            self.mount_up_enu[2],
        );
        if v.norm() > 1e-6 {
            v.normalize()
        } else {
            Vector3::new(0.0, 0.0, 1.0)
        }
    }
}

/// Plate-solve attitude pair for one axis calibration wiggle.
/// `r_cam_from_sky_*` are standard StarTrack `SolveResult.r_cam_from_sky` 3x3 rotation matrices
/// (rows = camera x_sky, y_sky, z_boresight in J2000).
#[derive(Debug, Clone)]
pub struct AxisCalMeasurement {
    pub commanded_steps: i32,
    pub r_cam_from_sky_start: Matrix3<f64>,
    pub t_start: DateTime<Utc>,
    pub r_cam_from_sky_end: Matrix3<f64>,
    pub t_end: DateTime<Utc>,
    /// Optional return solve after commanding `-commanded_steps` (measures mechanical backlash!).
    pub r_cam_from_sky_return: Option<Matrix3<f64>>,
    pub t_return: Option<DateTime<Utc>>,
}

#[derive(Debug, Clone)]
pub struct WiggleCalibrationInput {
    pub observer: ObserverLocation,
    pub az: AxisCalMeasurement,
    pub alt: AxisCalMeasurement,
}

/// Convert a camera attitude `R_cam_from_sky` at time `utc` into `R_enu_from_cam` (local fixed ground frame!).
/// This automatically removes Earth's sidereal rotation between `t_start` and `t_end`!
fn cam_to_enu_matrix(
    r_cam_from_sky: &Matrix3<f64>,
    obs: &ObserverLocation,
    utc: DateTime<Utc>,
) -> Matrix3<f64> {
    let r_sky_from_cam = r_cam_from_sky.transpose();
    rot_enu_from_eq(obs, utc) * r_sky_from_cam
}

/// Extract `(axis_unit_enu, angle_deg)` for a pure rigid mount rotation from `r_enu_start` to `r_enu_end`.
fn extract_enu_axis_angle(
    r_enu_start: &Matrix3<f64>,
    r_enu_end: &Matrix3<f64>,
) -> Result<(Vector3<f64>, f64)> {
    // R_enu_end = R_rot * R_enu_start  =>  R_rot = R_enu_end * R_enu_start^T
    let r_rot = r_enu_end * r_enu_start.transpose();
    let q = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r_rot));
    let angle_deg = q.angle().to_degrees();
    if angle_deg < 0.25 {
        bail!(
            "Calibration rotation too small ({angle_deg:.3}° < 0.25°) — increase test move or check motor coupling!"
        );
    }
    let axis = q
        .axis()
        .map(|u| u.into_inner())
        .unwrap_or_else(|| Vector3::new(0.0, 0.0, 1.0));
    Ok((axis.normalize(), angle_deg))
}

/// Solve full 3D mount calibration (exact steps/deg, motor polarities, backlash, AND ground base tilt)
/// from a 2-axis plate-solve wiggle test.
pub fn calibrate_from_wiggle_solves(input: &WiggleCalibrationInput) -> Result<MountCalibration> {
    if input.az.commanded_steps == 0 || input.alt.commanded_steps == 0 {
        bail!("calibration commanded_steps must be non-zero");
    }

    // --- 1. Azimuth axis ---
    let az_s = cam_to_enu_matrix(&input.az.r_cam_from_sky_start, &input.observer, input.az.t_start);
    let az_e = cam_to_enu_matrix(&input.az.r_cam_from_sky_end, &input.observer, input.az.t_end);
    let (az_axis_raw, az_angle_deg) = extract_enu_axis_angle(&az_s, &az_e)?;

    // In ENU (East=+X, North=+Y, Up=+Z), a right-handed +rotation around +Z moves North -> West (CCW),
    // while Astronomical Azimuth increases North -> East (CW, i.e., right-handed around -Z!).
    // Therefore:
    // - If `az_axis_raw.z < 0`, positive motor steps moved CW (+Azimuth)!
    // - Physical upward shaft `mount_up_enu` always points into upper hemisphere (`z > 0`).
    let sign_cmd_az = (input.az.commanded_steps as f64).signum();
    let az_polarity = if az_axis_raw.z < 0.0 {
        sign_cmd_az
    } else {
        -sign_cmd_az
    };
    let mount_up = if az_axis_raw.z >= 0.0 {
        az_axis_raw
    } else {
        -az_axis_raw
    };
    let az_steps_per_deg = (input.az.commanded_steps as f64).abs() / az_angle_deg;
    let base_tilt_deg = mount_up.z.clamp(-1.0, 1.0).acos().to_degrees();

    let az_backlash_steps = if let (Some(r_ret), Some(t_ret)) =
        (input.az.r_cam_from_sky_return, input.az.t_return)
    {
        let az_r = cam_to_enu_matrix(&r_ret, &input.observer, t_ret);
        let (_, ret_angle_deg) = extract_enu_axis_angle(&az_e, &az_r).unwrap_or((mount_up, az_angle_deg));
        let lost_deg = (az_angle_deg - ret_angle_deg).max(0.0);
        lost_deg * az_steps_per_deg
    } else {
        0.0
    };

    // --- 2. Altitude axis ---
    let alt_s = cam_to_enu_matrix(&input.alt.r_cam_from_sky_start, &input.observer, input.alt.t_start);
    let alt_e = cam_to_enu_matrix(&input.alt.r_cam_from_sky_end, &input.observer, input.alt.t_end);
    let (alt_axis_raw, alt_angle_deg) = extract_enu_axis_angle(&alt_s, &alt_e)?;

    // Determine Altitude polarity by checking whether the boresight's projection onto `mount_up` increased!
    let bore_start_enu = alt_s.column(2).into_owned(); // camera +Z boresight in ENU
    let bore_end_enu = alt_e.column(2).into_owned();
    let d_alt_proj = bore_end_enu.dot(&mount_up) - bore_start_enu.dot(&mount_up);
    let sign_cmd_alt = (input.alt.commanded_steps as f64).signum();
    let alt_polarity = if d_alt_proj >= 0.0 {
        sign_cmd_alt
    } else {
        -sign_cmd_alt
    };
    let alt_steps_per_deg = (input.alt.commanded_steps as f64).abs() / alt_angle_deg;

    let alt_backlash_steps = if let (Some(r_ret), Some(t_ret)) =
        (input.alt.r_cam_from_sky_return, input.alt.t_return)
    {
        let alt_r = cam_to_enu_matrix(&r_ret, &input.observer, t_ret);
        let (_, ret_angle_deg) = extract_enu_axis_angle(&alt_e, &alt_r).unwrap_or((alt_axis_raw, alt_angle_deg));
        let lost_deg = (alt_angle_deg - ret_angle_deg).max(0.0);
        lost_deg * alt_steps_per_deg
    } else {
        0.0
    };

    let ortho_deg = mount_up.dot(&alt_axis_raw).abs().clamp(0.0, 1.0).acos().to_degrees();

    Ok(MountCalibration {
        calibrated: true,
        az_steps_per_deg,
        alt_steps_per_deg,
        az_polarity,
        alt_polarity,
        az_backlash_steps,
        alt_backlash_steps,
        mount_up_enu: [mount_up.x, mount_up.y, mount_up.z],
        base_tilt_deg,
        axis_orthogonality_deg: ortho_deg,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::rot_mount_from_enu;
    use chrono::{Duration, TimeZone};
    use nalgebra::Unit;

    /// Build a synthetic `R_cam_from_sky` for a Dobsonian sitting on an un-level tilted base!
    fn synth_cam_from_sky(
        obs: &ObserverLocation,
        utc: DateTime<Utc>,
        mount_up_enu: Vector3<f64>,
        mount_az_deg: f64,
        mount_alt_deg: f64,
    ) -> Matrix3<f64> {
        let r_enu_from_mount = rot_mount_from_enu(mount_up_enu).transpose();
        // Rotate by Alt around Mount East (+X), then CW Az around Mount Up (-Z)
        let q_az = UnitQuaternion::from_axis_angle(
            &Unit::new_normalize(Vector3::new(0.0, 0.0, -1.0)),
            mount_az_deg.to_radians(),
        );
        let q_alt = UnitQuaternion::from_axis_angle(
            &Unit::new_normalize(Vector3::new(1.0, 0.0, 0.0)),
            mount_alt_deg.to_radians(),
        );
        // At mount_az=0, mount_alt=0, boresight (+Z_cam) points Mount North (+Y_mount),
        // camera down (+Y_cam) points -Z_mount, camera right (+X_cam) points +X_mount (East).
        let r_mount_from_cam_home = Matrix3::from_columns(&[
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(0.0, 1.0, 0.0),
        ]);
        let r_mount_from_cam = (q_az * q_alt).to_rotation_matrix().into_inner() * r_mount_from_cam_home;
        let r_enu_from_cam = r_enu_from_mount * r_mount_from_cam;
        let r_sky_from_cam = rot_enu_from_eq(obs, utc).transpose() * r_enu_from_cam;
        r_sky_from_cam.transpose()
    }

    #[test]
    fn self_calibration_recovers_gear_ratio_polarity_backlash_and_5deg_lawn_tilt() {
        let obs = ObserverLocation::default();
        let t0 = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();

        // Real Dobsonian sitting on a 5.0° sloped lawn!
        let true_tilt_rad = 5.0_f64.to_radians();
        let true_up = Vector3::new(
            true_tilt_rad.sin() * 0.6,
            true_tilt_rad.sin() * 0.8,
            true_tilt_rad.cos(),
        )
        .normalize();

        let true_az_spd = 3420.0; // real gear ratio (user doesn't even need to know this!)
        let true_alt_spd = 2875.0;
        let true_az_pol = 1.0;
        let true_alt_pol = -1.0; // Alt motor wired backwards!
        let true_az_bl_steps = 410.0;
        let true_alt_bl_steps = 260.0;

        let cmd_az = 10_000i32;
        let cmd_alt = 8_000i32;
        let d_az_fwd = true_az_pol * (cmd_az as f64) / true_az_spd;
        let d_az_ret = -true_az_pol * ((cmd_az as f64) - true_az_bl_steps) / true_az_spd;
        let d_alt_fwd = true_alt_pol * (cmd_alt as f64) / true_alt_spd;
        let d_alt_ret = -true_alt_pol * ((cmd_alt as f64) - true_alt_bl_steps) / true_alt_spd;

        let az0 = 135.0;
        let alt0 = 42.0;

        let input = WiggleCalibrationInput {
            observer: obs,
            az: AxisCalMeasurement {
                commanded_steps: cmd_az,
                r_cam_from_sky_start: synth_cam_from_sky(&obs, t0, true_up, az0, alt0),
                t_start: t0,
                r_cam_from_sky_end: synth_cam_from_sky(&obs, t0 + Duration::seconds(3), true_up, az0 + d_az_fwd, alt0),
                t_end: t0 + Duration::seconds(3),
                r_cam_from_sky_return: Some(synth_cam_from_sky(
                    &obs,
                    t0 + Duration::seconds(6),
                    true_up,
                    az0 + d_az_fwd + d_az_ret,
                    alt0,
                )),
                t_return: Some(t0 + Duration::seconds(6)),
            },
            alt: AxisCalMeasurement {
                commanded_steps: cmd_alt,
                r_cam_from_sky_start: synth_cam_from_sky(&obs, t0 + Duration::seconds(8), true_up, az0, alt0),
                t_start: t0 + Duration::seconds(8),
                r_cam_from_sky_end: synth_cam_from_sky(&obs, t0 + Duration::seconds(11), true_up, az0, alt0 + d_alt_fwd),
                t_end: t0 + Duration::seconds(11),
                r_cam_from_sky_return: Some(synth_cam_from_sky(
                    &obs,
                    t0 + Duration::seconds(14),
                    true_up,
                    az0,
                    alt0 + d_alt_fwd + d_alt_ret,
                )),
                t_return: Some(t0 + Duration::seconds(14)),
            },
        };

        let cal = calibrate_from_wiggle_solves(&input).expect("calibration succeeded");
        assert!(cal.calibrated);
        assert!((cal.az_steps_per_deg - true_az_spd).abs() < 1.0, "az_spd={}", cal.az_steps_per_deg);
        assert!((cal.alt_steps_per_deg - true_alt_spd).abs() < 1.0, "alt_spd={}", cal.alt_steps_per_deg);
        assert_eq!(cal.az_polarity, true_az_pol);
        assert_eq!(cal.alt_polarity, true_alt_pol);
        assert!((cal.base_tilt_deg - 5.0).abs() < 0.05, "tilt={}", cal.base_tilt_deg);
        assert!((cal.az_backlash_steps - true_az_bl_steps).abs() < 2.0);
        assert!((cal.alt_backlash_steps - true_alt_bl_steps).abs() < 2.0);
        assert!((cal.axis_orthogonality_deg - 90.0).abs() < 0.1);
    }
}
