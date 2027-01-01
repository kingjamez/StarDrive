//! Tilted-base Alt-Az astrometry and continuous sidereal velocity kinematics.
//!
//! Unlike standard Alt-Az controllers that assume a bubble-leveled base, StarDrive works directly
//! in the telescope's TRUE physical mount frame (whose Azimuth axis `mount_up_enu` is measured
//! automatically during the 15-second 3D plate-solve self-calibration!).

use chrono::{DateTime, Datelike, Duration, Timelike, Utc};
use nalgebra::{Matrix3, Vector3};
use serde::{Deserialize, Serialize};

/// Observer geographic coordinates.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ObserverLocation {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub elevation_m: f64,
}

impl Default for ObserverLocation {
    fn default() -> Self {
        Self {
            latitude_deg: 39.7392,
            longitude_deg: -104.9903,
            elevation_m: 1600.0,
        }
    }
}

/// Equatorial celestial coordinates (RA 0..360°, Dec -90..+90°).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct EquatorialCoord {
    pub ra_deg: f64,
    pub dec_deg: f64,
}

impl EquatorialCoord {
    pub fn new(ra_deg: f64, dec_deg: f64) -> Self {
        Self {
            ra_deg: ra_deg.rem_euclid(360.0),
            dec_deg: dec_deg.clamp(-90.0, 90.0),
        }
    }

    pub fn to_unit_vec(&self) -> Vector3<f64> {
        let ra = self.ra_deg.to_radians();
        let dec = self.dec_deg.to_radians();
        Vector3::new(dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin())
    }
}

/// Greenwich Mean Sidereal Time in degrees (0..360).
pub fn gmst_deg(utc: DateTime<Utc>) -> f64 {
    let mut y = utc.year() as f64;
    let mut m = utc.month() as f64;
    let d = utc.day() as f64
        + (utc.hour() as f64
            + (utc.minute() as f64
                + (utc.second() as f64 + utc.nanosecond() as f64 * 1e-9) / 60.0)
                / 60.0)
            / 24.0;
    if m <= 2.0 {
        y -= 1.0;
        m += 12.0;
    }
    let a = (y / 100.0).floor();
    let b = 2.0 - a + (a / 4.0).floor();
    let jd = (365.25 * (y + 4716.0)).floor() + (30.6001 * (m + 1.0)).floor() + d + b - 1524.5;
    let t = (jd - 2451545.0) / 36525.0;
    let gmst = 280.46061837
        + 360.98564736629 * (jd - 2451545.0)
        + 0.000387933 * t * t
        - (t * t * t) / 38710000.0;
    gmst.rem_euclid(360.0)
}

/// Local Mean Sidereal Time in degrees (0..360).
pub fn lmst_deg(utc: DateTime<Utc>, longitude_deg: f64) -> f64 {
    (gmst_deg(utc) + longitude_deg).rem_euclid(360.0)
}

/// Exact rotation matrix mapping Equatorial J2000/ICRS unit vectors -> Local ENU (East, North, Up).
///
/// ENU convention:
/// - `+X` = Local East
/// - `+Y` = Local North
/// - `+Z` = Local Zenith (Up)
pub fn rot_enu_from_eq(obs: &ObserverLocation, utc: DateTime<Utc>) -> Matrix3<f64> {
    let lst = lmst_deg(utc, obs.longitude_deg).to_radians();
    let lat = obs.latitude_deg.to_radians();

    // Basis vectors of Local ENU expressed in Equatorial coordinates:
    // Zenith (Up) = (cos(lat)cos(lst), cos(lat)sin(lst), sin(lat))
    // East        = (-sin(lst), cos(lst), 0)
    // North       = (-sin(lat)cos(lst), -sin(lat)sin(lst), cos(lat))
    let east = Vector3::new(-lst.sin(), lst.cos(), 0.0);
    let north = Vector3::new(-lat.sin() * lst.cos(), -lat.sin() * lst.sin(), lat.cos());
    let up = Vector3::new(lat.cos() * lst.cos(), lat.cos() * lst.sin(), lat.sin());

    Matrix3::from_rows(&[east.transpose(), north.transpose(), up.transpose()])
}

/// Convert an equatorial target to a unit vector in Local ENU (East, North, Up).
pub fn eq_to_enu(eq: EquatorialCoord, obs: &ObserverLocation, utc: DateTime<Utc>) -> Vector3<f64> {
    rot_enu_from_eq(obs, utc) * eq.to_unit_vec()
}

/// Build an orthonormal rotation matrix `R_mount_from_enu` whose `+Z` axis is the telescope's
/// physical Azimuth rotation shaft `mount_up_enu` (even on an un-level backyard lawn!).
pub fn rot_mount_from_enu(mount_up_enu: Vector3<f64>) -> Matrix3<f64> {
    let z_m = mount_up_enu.normalize();
    // Choose mount North as projection of true North `[0,1,0]` orthogonal to `z_m`
    let ref_n = if z_m.y.abs() < 0.95 {
        Vector3::new(0.0, 1.0, 0.0)
    } else {
        Vector3::new(1.0, 0.0, 0.0)
    };
    let x_m = ref_n.cross(&z_m).normalize(); // Mount East
    let y_m = z_m.cross(&x_m).normalize();   // Mount North
    Matrix3::from_rows(&[x_m.transpose(), y_m.transpose(), z_m.transpose()])
}

/// Convert a Local ENU unit vector into `(mount_az_deg, mount_alt_deg)` in the tilted mount frame.
/// - `mount_az_deg`: `0°` = Mount North, `90°` = Mount East (`+Az` = clockwise viewed from above).
/// - `mount_alt_deg`: `-90°..+90°` elevation above the tilted mount base plane.
pub fn enu_to_mount_az_alt(v_enu: Vector3<f64>, mount_up_enu: Vector3<f64>) -> (f64, f64) {
    let v_m = rot_mount_from_enu(mount_up_enu) * v_enu.normalize();
    let alt_deg = v_m.z.clamp(-1.0, 1.0).asin().to_degrees();
    let az_deg = v_m.x.atan2(v_m.y).to_degrees().rem_euclid(360.0);
    (az_deg, alt_deg)
}

/// Shortest signed angular delta `target - current` wrapped into `[-180, +180]` degrees.
pub fn shortest_angle_diff_deg(target_deg: f64, current_deg: f64) -> f64 {
    let mut d = (target_deg - current_deg).rem_euclid(360.0);
    if d > 180.0 {
        d -= 360.0;
    }
    d
}

/// Instantaneous Alt-Az tracking velocities & field-rotation rate in the tilted mount frame.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TiltedTrackingRates {
    pub mount_az_deg: f64,
    pub mount_alt_deg: f64,
    pub true_az_deg: f64,
    pub true_alt_deg: f64,
    /// Required Azimuth velocity in degrees/sec (`+` = clockwise / East-from-North).
    pub az_deg_per_sec: f64,
    /// Required Altitude velocity in degrees/sec (`+` = raising tube).
    pub alt_deg_per_sec: f64,
    /// Optical field rotation rate in degrees/sec (for Axis 2 Derotator or exposure planning!).
    pub field_rot_deg_per_sec: f64,
    /// True if target is very close to the mount's zenith keyhole (`alt > 87.5°`).
    pub near_zenith_keyhole: bool,
}

/// Compute exact continuous tracking velocities `(dAz/dt, dAlt/dt, dPA/dt)` for a tilted Alt-Az
/// mount using symmetric finite-difference over `±0.5s` on Earth's exact sidereal rotation.
pub fn compute_tilted_altaz_rates(
    target: EquatorialCoord,
    obs: &ObserverLocation,
    utc: DateTime<Utc>,
    mount_up_enu: Vector3<f64>,
    max_track_dps: f64,
) -> TiltedTrackingRates {
    let dt_s = 0.5;
    let t_minus = utc - Duration::milliseconds(500);
    let t_plus = utc + Duration::milliseconds(500);

    let v0 = eq_to_enu(target, obs, utc);
    let vm = eq_to_enu(target, obs, t_minus);
    let vp = eq_to_enu(target, obs, t_plus);

    let (true_az_deg, true_alt_deg) = enu_to_mount_az_alt(v0, Vector3::new(0.0, 0.0, 1.0));
    let (az0, alt0) = enu_to_mount_az_alt(v0, mount_up_enu);
    let (az_m, alt_m) = enu_to_mount_az_alt(vm, mount_up_enu);
    let (az_p, alt_p) = enu_to_mount_az_alt(vp, mount_up_enu);

    let raw_az_dps = shortest_angle_diff_deg(az_p, az_m) / (2.0 * dt_s);
    let raw_alt_dps = (alt_p - alt_m) / (2.0 * dt_s);

    // Parallactic / field rotation rate: rate of rotation of celestial North around boresight
    let pole_eq = Vector3::new(0.0, 0.0, 1.0);
    let pa = |t: DateTime<Utc>, v_e: Vector3<f64>| -> f64 {
        let r_m = rot_mount_from_enu(mount_up_enu);
        let bore_m = (r_m * v_e).normalize();
        let pole_m = (r_m * (rot_enu_from_eq(obs, t) * pole_eq)).normalize();
        let z_m = Vector3::new(0.0, 0.0, 1.0);
        // Project mount-up and celestial-pole orthogonal to boresight
        let up_proj = (z_m - bore_m * z_m.dot(&bore_m)).normalize();
        let north_proj = (pole_m - bore_m * pole_m.dot(&bore_m)).normalize();
        let right_proj = bore_m.cross(&up_proj).normalize();
        north_proj.dot(&right_proj).atan2(north_proj.dot(&up_proj)).to_degrees()
    };
    let field_rot_dps = if alt0.abs() < 89.0 && target.dec_deg.abs() < 89.0 {
        shortest_angle_diff_deg(pa(t_plus, vp), pa(t_minus, vm)) / (2.0 * dt_s)
    } else {
        0.0
    };

    let near_zenith = alt0 > 87.5;
    let clamp = max_track_dps.max(0.05);
    TiltedTrackingRates {
        mount_az_deg: az0,
        mount_alt_deg: alt0,
        true_az_deg,
        true_alt_deg,
        az_deg_per_sec: raw_az_dps.clamp(-clamp, clamp),
        alt_deg_per_sec: raw_alt_dps.clamp(-clamp, clamp),
        field_rot_deg_per_sec: field_rot_dps.clamp(-clamp, clamp),
        near_zenith_keyhole: near_zenith,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::TimeZone;

    #[test]
    fn altaz_sidereal_rates_match_celestial_mechanics() {
        let obs = ObserverLocation {
            latitude_deg: 40.0,
            longitude_deg: -105.0,
            elevation_m: 1600.0,
        };
        let utc = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();
        let lst = lmst_deg(utc, obs.longitude_deg);

        // Star transiting due South on the celestial equator (HA = 0, Dec = 0 -> Alt = 50°, Az = 180°):
        // At transit: dAlt/dt ≈ 0, dAz/dt = +omega_earth * cos(0) / cos(50°) ≈ +0.0065 deg/s!
        let south_star = EquatorialCoord::new(lst, 0.0);
        let rates = compute_tilted_altaz_rates(
            south_star,
            &obs,
            utc,
            Vector3::new(0.0, 0.0, 1.0),
            5.0,
        );
        assert!((rates.true_alt_deg - 50.0).abs() < 0.2);
        assert!(rates.alt_deg_per_sec.abs() < 0.0005, "dAlt/dt at transit should be ~0, got {}", rates.alt_deg_per_sec);
        assert!(rates.az_deg_per_sec > 0.0055 && rates.az_deg_per_sec < 0.0075, "unexpected dAz/dt={}", rates.az_deg_per_sec);
    }
}
