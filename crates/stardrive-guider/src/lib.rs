//! StarDrive PHD2-Style Multi-Star Autoguider & Field Derotator Engine (`stardrive-guider`).
//!
//! Designed for dedicated 2nd guide cameras (finder scope or Off-Axis Guider / OAG) running on
//! Raspberry Pi / Linux SBCs (and mirrored in zero-heap C++17 for ESP32-P4 MIPI-CSI boards!):
//! - Fast sub-pixel multi-star centroiding with local sky-annulus subtraction & hot-pixel rejection
//! - Automatic arbitrary-angle / arbitrary-parity `2×2` Jacobian guide-camera calibration
//! - SNR-weighted 2D rigid alignment measuring BOTH `(dx, dy)` translation AND `dtheta` field rotation
//! - Hysteresis + min-move + anti-windup PI velocity controller feeding `GuideVelocityTrim`
//!   directly into `MountController::tick_tracking()` for Az, Alt, AND Axis 2 Field Derotator!

pub mod calibrate;
pub mod stars;
pub mod tracker;

pub use calibrate::{calibrate_guide_camera, GuideCameraCalibration};
pub use stars::{detect_guide_stars_u8, detect_guide_stars_u16, GuideStar, StarDetectConfig};
pub use tracker::{AutoGuider, GuiderConfig, GuiderState, GuiderTelemetry};
