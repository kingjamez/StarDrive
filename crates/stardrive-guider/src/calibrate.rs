//! Automatic 2-Axis Guide Camera Calibration (`px -> mount Az/Alt deg` Jacobian).
//!
//! Works at ANY guide camera rotation angle (0–360°), ANY optical parity (straight finder scope
//! OR mirrored OAG prism!), and ANY focal length / pixel size!

use anyhow::{bail, Result};
use nalgebra::{Matrix2, Vector2};
use serde::{Deserialize, Serialize};

/// Calibrated mapping from guide-camera pixel offsets `(dx_px, dy_px)` to mount angular error `(d_az_deg, d_alt_deg)`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct GuideCameraCalibration {
    /// 2×2 Jacobian `J` (row-major `[j00, j01, j10, j11]`):
    /// `d_az_deg  = j00 * dx_px + j01 * dy_px`
    /// `d_alt_deg = j10 * dx_px + j11 * dy_px`
    pub deg_per_px_matrix: [f64; 4],
    /// Derived guide-camera plate scale in arcseconds per pixel.
    pub arcsec_per_px: f64,
    /// Guide camera rotation angle relative to mount Az axis (degrees).
    pub camera_angle_deg: f64,
    /// `true` if optics invert parity (e.g. odd number of reflections in an OAG prism/diagonal).
    pub mirrored_parity: bool,
    /// Measured orthogonality between Az and Alt axes in the guide image (ideal = 90°).
    pub orthogonality_deg: f64,
}

impl GuideCameraCalibration {
    /// Convert a measured star displacement `(dx_px, dy_px)` in the guide frame into mount `(d_az_deg, d_alt_deg)`.
    pub fn px_to_mount_deg(&self, dx_px: f64, dy_px: f64) -> (f64, f64) {
        let m = self.deg_per_px_matrix;
        (m[0] * dx_px + m[1] * dy_px, m[2] * dx_px + m[3] * dy_px)
    }
}

/// Calibrate guide camera orientation, parity, and scale from two known mount calibration nudges:
/// - `az_nudge_deg`: commanded mount Azimuth nudge (e.g. `+0.02°` = 72"), producing star shift `az_shift_px`
/// - `alt_nudge_deg`: commanded mount Altitude nudge (e.g. `+0.02°` = 72"), producing star shift `alt_shift_px`
pub fn calibrate_guide_camera(
    az_nudge_deg: f64,
    az_shift_px: (f64, f64),
    alt_nudge_deg: f64,
    alt_shift_px: (f64, f64),
) -> Result<GuideCameraCalibration> {
    if az_nudge_deg.abs() < 1e-4 || alt_nudge_deg.abs() < 1e-4 {
        bail!("Guide calibration nudges too small");
    }
    let col_az = Vector2::new(az_shift_px.0 / az_nudge_deg, az_shift_px.1 / az_nudge_deg);
    let col_alt = Vector2::new(alt_shift_px.0 / alt_nudge_deg, alt_shift_px.1 / alt_nudge_deg);

    if col_az.norm() < 5.0 || col_alt.norm() < 5.0 {
        bail!("Guide star shift too small to calibrate (< 5 px/deg)");
    }

    // Forward matrix `P = [px_per_deg_az | px_per_deg_alt]` maps `(d_az_deg, d_alt_deg) -> (dx_px, dy_px)`
    let p = Matrix2::from_columns(&[col_az, col_alt]);
    let det = p.determinant();
    if det.abs() < 1e-6 {
        bail!("Az and Alt calibration vectors are collinear (det={det})");
    }
    let inv = p
        .try_inverse()
        .ok_or_else(|| anyhow::anyhow!("Guide camera Jacobian not invertible"))?;

    let avg_px_per_deg = 0.5 * (col_az.norm() + col_alt.norm());
    let arcsec_per_px = 3600.0 / avg_px_per_deg;
    let camera_angle_deg = col_az.y.atan2(col_az.x).to_degrees().rem_euclid(360.0);
    let cos_ortho = (col_az.dot(&col_alt) / (col_az.norm() * col_alt.norm())).clamp(-1.0, 1.0);
    let orthogonality_deg = cos_ortho.acos().to_degrees();
    let mirrored_parity = det < 0.0;

    Ok(GuideCameraCalibration {
        deg_per_px_matrix: [inv[(0, 0)], inv[(0, 1)], inv[(1, 0)], inv[(1, 1)]],
        arcsec_per_px,
        camera_angle_deg,
        mirrored_parity,
        orthogonality_deg,
    })
}
