//! StarDrive Telescope Mount Brain (`stardrive-mount`)
//!
//! Encoder-free, Klipper-style telescope mount control shared between:
//! - Any-Linux daemon (`stardrive-daemon` on Raspberry Pi 3/4/5, BTT Pi v1.2.1, x86)
//! - iOS StarTrack app (Pi-free travel mode over Wi-Fi UDP to ESP32)
//!
//! Core capabilities:
//! - 15-second 3D quaternion plate-solve self-calibration (exact steps/deg, polarity, backlash, AND un-level base tilt!)
//! - Continuous tilted-base Alt-Az sidereal velocity & field-rotation rate computation
//! - Closed-loop Plate-Solve GoTo + PHD2 multi-star velocity-trim autoguiding

pub mod calibration;
pub mod goto;
pub mod kinematics;

pub use calibration::{
    calibrate_from_wiggle_solves, AxisCalMeasurement, MountCalibration, WiggleCalibrationInput,
};
pub use goto::{GotoConfig, GotoPhase, GuideVelocityTrim, MountController, MountStatus};
pub use kinematics::{
    enu_to_mount_az_alt, eq_to_enu, compute_tilted_altaz_rates, EquatorialCoord, ObserverLocation,
    TiltedTrackingRates,
};
