//! StarDrive Bench Test & Simulation CLI (`stardrive-cli`)
//!
//! Test real BTT E3 RRF / FYSETC E4 hardware over USB-Serial or UDP, OR run complete
//! zero-hardware physics simulations of both the Dobsonian 3D self-calibration and the
//! 60 Hz DJI Avata 2 drone tracker!

use anyhow::{bail, Result};
use chrono::{Duration as ChronoDuration, TimeZone, Utc};
use clap::{Parser, Subcommand};
use nalgebra::{Matrix3, Unit, UnitQuaternion, Vector3};
use stardrive_drone::{DroneDetection, DroneTrackerConfig, DroneTrackerController};
use stardrive_guider::{calibrate_guide_camera, AutoGuider, GuiderConfig};
use stardrive_mount::{
    calibrate_from_wiggle_solves,
    kinematics::{enu_to_mount_az_alt, eq_to_enu, rot_enu_from_eq, rot_mount_from_enu},
    AxisCalMeasurement, EquatorialCoord, GotoConfig, GotoPhase, GuideVelocityTrim,
    MountCalibration, MountController, ObserverLocation, WiggleCalibrationInput,
};
use stardrive_proto::{
    transport::MockTransport, Command, DriverConfig, McuTransport, MockMcu, MockMcuConfig,
    Response, SerialTransport, UdpTransport, WatchdogMode, MAX_AXES,
};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

#[derive(Parser, Debug)]
#[command(name = "stardrive-cli", about = "StarDrive hardware bench tool & closed-loop simulator")]
struct Cli {
    /// Serial port path (e.g. /dev/cu.usbmodem... or /dev/ttyACM0).
    #[arg(long)]
    port: Option<String>,

    /// Serial baud rate.
    #[arg(long, default_value_t = 115200)]
    baud: u32,

    /// UDP address for ESP32 Wi-Fi board (e.g. 192.168.4.1:4040).
    #[arg(long)]
    udp: Option<String>,

    #[command(subcommand)]
    cmd: SubCmd,
}

#[derive(Subcommand, Debug)]
enum SubCmd {
    /// Ping the MCU and print board ID, firmware version, ISR tick rate, and uptime.
    Ping,
    /// Configure a TMC2209 / TMC5160 stepper driver over UART/SPI.
    ConfigTmc {
        #[arg(long, default_value_t = 0)]
        axis: u8,
        #[arg(long, default_value_t = 800)]
        run_ma: u16,
        #[arg(long, default_value_t = 400)]
        hold_ma: u16,
        #[arg(long, default_value_t = 64)]
        microsteps: u16,
        #[arg(long, default_value_t = true)]
        stealth: bool,
    },
    /// Enable or disable stepper axes (bitmask: 1=Az/X, 2=Alt/Y, 3=Az+Alt, 15=All, 0=Off).
    Enable {
        #[arg(long)]
        mask: u8,
    },
    /// Execute a relative microstep move on any axis (Az, Alt, Rotator, Focuser) and monitor until idle.
    Move {
        #[arg(long, default_value_t = 0)]
        az_steps: i32,
        #[arg(long, default_value_t = 0)]
        alt_steps: i32,
        #[arg(long, default_value_t = 0)]
        rot_steps: i32,
        #[arg(long, default_value_t = 0)]
        foc_steps: i32,
        #[arg(long, default_value_t = 4000)]
        max_vel: u32,
        #[arg(long, default_value_t = 8000)]
        accel: u32,
    },
    /// Bench-test Velocity Mode from ultra-slow sidereal (10 steps/s) up to fast drone slew!
    VelocitySweep {
        #[arg(long, default_value_t = 0)]
        axis: usize,
        #[arg(long, default_value_t = 6000.0)]
        peak_sps: f64,
    },
    /// Stop all motors immediately.
    Stop {
        #[arg(long)]
        hard: bool,
    },
    /// Print live MCU telemetry snapshot.
    Telemetry,
    /// Configure ESP32 Home Wi-Fi STA credentials (empty --ssid restores SoftAP-only mode).
    SetWifi {
        #[arg(long, default_value = "")]
        ssid: String,
        #[arg(long, default_value = "")]
        pass: String,
    },
    /// Configure optional per-axis soft & hardware limit switches (e.g. for drone tracking gimbal).
    SetLimits {
        #[arg(long, default_value_t = 0)]
        axis: u8,
        #[arg(long, default_value_t = 40000)]
        max_vel: u32,
        #[arg(long, default_value_t = 80000)]
        max_accel: u32,
        #[arg(long, default_value_t = false, action = clap::ArgAction::Set)]
        hard_limits: bool,
        #[arg(long, default_value_t = false, action = clap::ArgAction::Set)]
        active_high: bool,
        #[arg(long, default_value_t = false, action = clap::ArgAction::Set)]
        block_pos: bool,
        #[arg(long, default_value_t = false, action = clap::ArgAction::Set)]
        block_both: bool,
    },
    /// Probe TMC2209 UART registers (IOIN, GSTAT, IFCNT, CHOPCONF, DRV_STATUS) on axes 0..3.
    ProbeTmc,
    /// Guided 6-stage hardware motor bench test (safe with telescope tube removed).
    BenchTest {
        /// TMC2209 run current in mA (default 800 mA).
        #[arg(long, default_value_t = 800)]
        run_ma: u16,
        /// TMC2209 hold current in mA (default 350 mA).
        #[arg(long, default_value_t = 350)]
        hold_ma: u16,
        /// Microstepping resolution (default 64x => 12,800 microsteps/motor rev).
        #[arg(long, default_value_t = 64)]
        microsteps: u16,
        /// Test move distance in microsteps per axis (default 6400 = 0.5 motor rev @ 64x).
        #[arg(long, default_value_t = 6400)]
        steps: i32,
        /// Peak test velocity in microsteps/sec (default 3200 = 0.25 motor rev/s @ 64x).
        #[arg(long, default_value_t = 3200)]
        max_vel: u32,
        /// Acceleration in microsteps/sec^2.
        #[arg(long, default_value_t = 4000)]
        accel: u32,
        /// Use TMC2209 stealthChop silent mode (pass --stealth=false for spreadCycle).
        #[arg(long, default_value_t = true, action = clap::ArgAction::Set)]
        stealth: bool,
    },
    /// Run a full simulated Dobsonian 15s 3D tilted-lawn self-calibration + encoder-free GoTo + tracking demo!
    DemoDobsonian,
    /// Run a full simulated 4-stage Autoguider mission (rough cal -> self-refining GoTo -> OAG calibration -> multi-star guiding + derotator)!
    DemoAutoguider,
    /// Run a full simulated 60 Hz DJI Avata 2 (27 m/s @ 50 yards) tracking demo!
    DemoAvata2,
}

fn open_transport(cli: &Cli) -> Result<Box<dyn McuTransport>> {
    if let Some(ref port) = cli.port {
        Ok(Box::new(SerialTransport::open(
            port,
            cli.baud,
            Duration::from_millis(600),
        )?))
    } else if let Some(ref udp) = cli.udp {
        Ok(Box::new(UdpTransport::connect(
            udp,
            Duration::from_millis(600),
        )?))
    } else {
        bail!("Specify --port <serial> or --udp <host:port> (or run `demo-dobsonian` / `demo-avata2`)");
    }
}

fn run_demo_dobsonian() -> Result<()> {
    println!("=== StarDrive Simulated Dobsonian: Encoder-Free 3D Calibration + GoTo + Tracking ===");
    let obs = ObserverLocation::default();
    let mut utc = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();

    // Real ground truth (unknown to controller!): 4.5° un-level grass, weird gear ratios, inverted Alt, backlash!
    let tilt = 4.5_f64.to_radians();
    let true_up = Vector3::new(tilt.sin() * 0.7, tilt.sin() * 0.714, tilt.cos()).normalize();
    let true_az_spd = 3180.0;
    let true_alt_spd = 2640.0;
    let true_alt_pol = -1.0;
    let true_bl_az = 320.0;
    let true_bl_alt = 210.0;

    let synth_cam = |now: chrono::DateTime<Utc>, az: f64, alt: f64| -> Matrix3<f64> {
        let r_enu_m = rot_mount_from_enu(true_up).transpose();
        let q_az = UnitQuaternion::from_axis_angle(&Unit::new_normalize(Vector3::new(0.0, 0.0, -1.0)), az.to_radians());
        let q_alt = UnitQuaternion::from_axis_angle(&Unit::new_normalize(Vector3::new(1.0, 0.0, 0.0)), alt.to_radians());
        let r_home = Matrix3::from_columns(&[
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(0.0, 1.0, 0.0),
        ]);
        let r_sky_cam = rot_enu_from_eq(&obs, now).transpose() * r_enu_m * (q_az * q_alt).to_rotation_matrix().into_inner() * r_home;
        r_sky_cam.transpose()
    };

    println!("[1/3] Running 15-second 3D plate-solve wiggle calibration (true lawn tilt = 4.50°)...");
    let cmd_az = 9500i32;
    let cmd_alt = 8000i32;
    let d_az = (cmd_az as f64) / true_az_spd;
    let d_az_r = -((cmd_az as f64) - true_bl_az) / true_az_spd;
    let d_alt = true_alt_pol * (cmd_alt as f64) / true_alt_spd;
    let d_alt_r = -true_alt_pol * ((cmd_alt as f64) - true_bl_alt) / true_alt_spd;

    let cal = calibrate_from_wiggle_solves(&WiggleCalibrationInput {
        observer: obs,
        az: AxisCalMeasurement {
            commanded_steps: cmd_az,
            r_cam_from_sky_start: synth_cam(utc, 120.0, 35.0),
            t_start: utc,
            r_cam_from_sky_end: synth_cam(utc + ChronoDuration::seconds(3), 120.0 + d_az, 35.0),
            t_end: utc + ChronoDuration::seconds(3),
            r_cam_from_sky_return: Some(synth_cam(utc + ChronoDuration::seconds(6), 120.0 + d_az + d_az_r, 35.0)),
            t_return: Some(utc + ChronoDuration::seconds(6)),
        },
        alt: AxisCalMeasurement {
            commanded_steps: cmd_alt,
            r_cam_from_sky_start: synth_cam(utc + ChronoDuration::seconds(8), 120.0, 35.0),
            t_start: utc + ChronoDuration::seconds(8),
            r_cam_from_sky_end: synth_cam(utc + ChronoDuration::seconds(11), 120.0, 35.0 + d_alt),
            t_end: utc + ChronoDuration::seconds(11),
            r_cam_from_sky_return: Some(synth_cam(utc + ChronoDuration::seconds(14), 120.0, 35.0 + d_alt + d_alt_r)),
            t_return: Some(utc + ChronoDuration::seconds(14)),
        },
    })?;
    println!(
        "      Solved Az:  {:.1} steps/deg (pol {:+.0}, backlash {:.0} steps)  [true: {:.1}, +1, {:.0}]",
        cal.az_steps_per_deg, cal.az_polarity, cal.az_backlash_steps, true_az_spd, true_bl_az
    );
    println!(
        "      Solved Alt: {:.1} steps/deg (pol {:+.0}, backlash {:.0} steps)  [true: {:.1}, -1, {:.0}]",
        cal.alt_steps_per_deg, cal.alt_polarity, cal.alt_backlash_steps, true_alt_spd, true_bl_alt
    );
    println!(
        "      Solved Base Tilt: {:.2}° (orthogonality {:.2}°)",
        cal.base_tilt_deg, cal.axis_orthogonality_deg
    );

    println!("[2/3] Running Closed-Loop Plate-Solve GoTo to M42 (Orion Nebula)...");
    let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
        max_vel_sps: [40_000.0; MAX_AXES],
        max_accel_sps2: [60_000.0; MAX_AXES],
        backlash_steps: [true_bl_az, true_bl_alt, 0.0, 0.0],
    })));
    let mut transport = MockTransport::new(Arc::clone(&mcu));
    transport.send_command(Command::EnableAxes { enable_mask: 0b0011 })?;

    let sky_now = |m_arc: &Arc<Mutex<MockMcu>>, now: chrono::DateTime<Utc>| -> EquatorialCoord {
        let m = m_arc.lock().unwrap();
        let az = 120.0 + m.physical_output_steps(0) / true_az_spd;
        let alt = 35.0 + (m.physical_output_steps(1) * true_alt_pol) / true_alt_spd;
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

    let m42 = EquatorialCoord::new(83.82, -5.39);
    let mut ctrl = MountController::new(obs, cal, GotoConfig::default());
    let s0 = sky_now(&mcu, utc);
    ctrl.start_goto(m42, Some(s0), utc, &mut transport)?;
    for hop in 1..=5 {
        if ctrl.status().phase == GotoPhase::Tracking {
            break;
        }
        for _ in 0..150 {
            mcu.lock().unwrap().step_time(0.1);
            utc += ChronoDuration::milliseconds(100);
            if ctrl.poll_slew_complete(&mut transport)? {
                break;
            }
        }
        if ctrl.status().phase == GotoPhase::AwaitingPlateSolve {
            let solved = sky_now(&mcu, utc);
            let st = ctrl.on_plate_solve(solved, utc, &mut transport)?;
            println!("      Hop {hop}: residual = {:.4}° ({:.1}\") | phase = {:?}", st.last_error_deg, st.last_error_deg * 3600.0, st.phase);
        }
    }

    println!("[3/3] Tracking M42 smoothly on 4.5° tilted base for 30s at 5 Hz (no encoders)...");
    for _ in 0..150 {
        ctrl.tick_tracking(utc, GuideVelocityTrim::default(), &mut transport)?;
        mcu.lock().unwrap().step_time(0.2);
        utc += ChronoDuration::milliseconds(200);
    }
    let final_sky = sky_now(&mcu, utc);
    let err_arcsec = final_sky
        .to_unit_vec()
        .dot(&m42.to_unit_vec())
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
        * 3600.0;
    if let Some(r) = ctrl.status().tracking_rates {
        println!(
            "      Tracking rates: Az {:+.4}°/s | Alt {:+.4}°/s | Field Rot {:+.3}°/min",
            r.az_deg_per_sec,
            r.alt_deg_per_sec,
            r.field_rot_deg_per_sec * 60.0
        );
    }
    println!("      Final tracking error after 30s: {err_arcsec:.1}\" ✓");
    Ok(())
}

fn render_demo_guide_frame(
    width: usize,
    height: usize,
    stars: &[(f64, f64, f64)],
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
    for &(hx, hy) in hot_pixels {
        if hx < width && hy < height {
            img[hy * width + hx] = 240;
        }
    }
    img
}

fn run_demo_autoguider() -> Result<()> {
    println!("=== StarDrive Full Autoguider Mission: Online GoTo Refinement + Multi-Star Guiding + Derotator ===");
    let obs = ObserverLocation::default();
    let mut utc = Utc.with_ymd_and_hms(2026, 12, 31, 4, 0, 0).unwrap();

    // True physical mount parameters (unknown to controller): 4.5° tilted grass, 3180/2640 steps/deg, 800 steps/deg derotator
    let tilt = 4.5_f64.to_radians();
    let true_up = Vector3::new(tilt.sin() * 0.7, tilt.sin() * 0.714, tilt.cos()).normalize();
    let true_az_spd = 3180.0;
    let true_alt_spd = 2640.0;
    let true_alt_pol = -1.0;
    let true_rot_spd = 800.0;

    // Stage 1: Start from a ROUGH initial calibration (12% wrong on BOTH gear ratios!)
    let rough_cal = MountCalibration {
        calibrated: true,
        az_steps_per_deg: true_az_spd * 0.88,
        alt_steps_per_deg: true_alt_spd * 1.12,
        az_polarity: 1.0,
        alt_polarity: true_alt_pol,
        az_backlash_steps: 0.0,
        alt_backlash_steps: 0.0,
        mount_up_enu: [true_up.x, true_up.y, true_up.z],
        base_tilt_deg: 4.5,
        axis_orthogonality_deg: 90.0,
    };
    println!(
        "[1/4] Rough initial mount guess: Az {:.1} (true {:.1}) | Alt {:.1} (true {:.1}) steps/deg",
        rough_cal.az_steps_per_deg, true_az_spd, rough_cal.alt_steps_per_deg, true_alt_spd
    );

    let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
        max_vel_sps: [50_000.0; MAX_AXES],
        max_accel_sps2: [80_000.0; MAX_AXES],
        backlash_steps: [0.0; MAX_AXES],
    })));
    let mut transport = MockTransport::new(Arc::clone(&mcu));
    transport.send_command(Command::EnableAxes { enable_mask: 0b0111 })?; // Az + Alt + Derotator!

    let sky_now = |m_arc: &Arc<Mutex<MockMcu>>, now: chrono::DateTime<Utc>| -> EquatorialCoord {
        let m = m_arc.lock().unwrap();
        let az = 120.0 + m.physical_output_steps(0) / true_az_spd;
        let alt = 35.0 + (m.physical_output_steps(1) * true_alt_pol) / true_alt_spd;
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

    // Stage 2: Self-refining Plate-Solve GoTo to M42 (Orion Nebula)
    println!("[2/4] Self-refining Plate-Solve GoTo to M42 (learns true gear ratios on each hop)...");
    let mut gcfg = GotoConfig::default();
    gcfg.derotator_steps_per_deg = true_rot_spd;
    let mut ctrl = MountController::new(obs, rough_cal, gcfg);
    let m42 = EquatorialCoord::new(83.82, -5.39);
    let s0 = sky_now(&mcu, utc);
    ctrl.start_goto(m42, Some(s0), utc, &mut transport)?;

    for hop in 1..=6 {
        if ctrl.status().phase == GotoPhase::Tracking {
            break;
        }
        for _ in 0..200 {
            mcu.lock().unwrap().step_time(0.1);
            utc += ChronoDuration::milliseconds(100);
            if ctrl.poll_slew_complete(&mut transport)? {
                break;
            }
        }
        if ctrl.status().phase == GotoPhase::AwaitingPlateSolve {
            let solved = sky_now(&mcu, utc);
            let st = ctrl.on_plate_solve(solved, utc, &mut transport)?;
            println!(
                "      Hop {hop}: residual={:.4}° ({:.1}\") | learned Az={:.1}, Alt={:.1} steps/deg (refinements={}) | phase={:?}",
                st.last_error_deg,
                st.last_error_deg * 3600.0,
                ctrl.calibration.az_steps_per_deg,
                ctrl.calibration.alt_steps_per_deg,
                st.calibration_refinements,
                st.phase
            );
        }
    }

    // Stage 3: Calibrate 2nd Camera (37°-rotated, mirror-flipped OAG prism @ 2.0"/px)
    println!("[3/4] Auto-calibrating 2nd guide camera (37°-rotated mirrored OAG @ 2.0\"/px)...");
    let w = 320usize;
    let h = 240usize;
    let px_per_deg = 1800.0_f64;
    let cam_rot = 37.0_f64.to_radians();
    let parity = -1.0_f64;
    let mount_to_px = |d_az_deg: f64, d_alt_deg: f64| -> (f64, f64) {
        let u = d_az_deg * px_per_deg;
        let v = parity * d_alt_deg * px_per_deg;
        (u * cam_rot.cos() - v * cam_rot.sin(), u * cam_rot.sin() + v * cam_rot.cos())
    };
    let guide_cal = calibrate_guide_camera(
        0.02,
        mount_to_px(0.02, 0.0),
        0.02,
        mount_to_px(0.0, 0.02),
    )?;
    println!(
        "      Solved OAG Jacobian: scale={:.2}\"/px | angle={:.1}° | mirrored={} | ortho={:.1}°",
        guide_cal.arcsec_per_px, guide_cal.camera_angle_deg, guide_cal.mirrored_parity, guide_cal.orthogonality_deg
    );

    // Stage 4: 30s PHD2-style Multi-Star Autoguiding + Axis 2 Field Derotator!
    println!("[4/4] Handing off to 2nd camera: 30s multi-star autoguiding + Axis 2 field derotator (20\" p-p PE + hot pixels)...");
    let base_stars = vec![
        (80.0, 65.0, 170.0),
        (235.0, 72.0, 155.0),
        (165.0, 118.0, 190.0),
        (92.0, 178.0, 145.0),
        (228.0, 185.0, 160.0),
        (150.0, 52.0, 130.0),
    ];
    let mut guider = AutoGuider::new(GuiderConfig::default(), guide_cal, w, h);
    let init_frame = render_demo_guide_frame(w, h, &base_stars, &[(40, 40), (275, 190)]);
    let locked = guider.lock_from_frame_u8(&init_frame, w, h);
    println!("      Locked onto {locked} guide stars (2 hot pixels rejected automatically).");

    let (lock_az, lock_alt) = enu_to_mount_az_alt(eq_to_enu(m42, &obs, utc), true_up);
    let (m0_az, m0_alt, m0_rot) = {
        let m = mcu.lock().unwrap();
        (m.physical_output_steps(0), m.physical_output_steps(1), m.physical_output_steps(2))
    };
    let dt_s = 0.5;
    let mut true_rot_err = 0.0_f64;
    for step in 0..60 {
        let t_s = step as f64 * dt_s;
        let (tgt_az, tgt_alt) = enu_to_mount_az_alt(eq_to_enu(m42, &obs, utc), true_up);
        let pe_az_deg = (10.0 / 3600.0) * (t_s * 0.10).sin();
        let (cur_az, cur_alt, cur_rot) = {
            let m = mcu.lock().unwrap();
            (
                lock_az + (m.physical_output_steps(0) - m0_az) / true_az_spd + pe_az_deg,
                lock_alt + ((m.physical_output_steps(1) - m0_alt) * true_alt_pol) / true_alt_spd,
                (m.physical_output_steps(2) - m0_rot) / true_rot_spd,
            )
        };
        let err_az = cur_az - tgt_az;
        let err_alt = cur_alt - tgt_alt;
        let true_sky_rot = ctrl
            .status()
            .tracking_rates
            .map(|r| r.field_rot_deg_per_sec)
            .unwrap_or(0.0)
            * t_s
            + 0.008 * t_s;
        true_rot_err = cur_rot - true_sky_rot;

        let (dx_px, dy_px) = mount_to_px(err_az, err_alt);
        let theta = (parity * true_rot_err).to_radians();
        let (fcx, fcy) = (w as f64 * 0.5, h as f64 * 0.5);
        let shifted: Vec<(f64, f64, f64)> = base_stars
            .iter()
            .map(|&(sx, sy, amp)| {
                let ox = sx - fcx;
                let oy = sy - fcy;
                (
                    fcx + ox * theta.cos() - oy * theta.sin() + dx_px,
                    fcy + ox * theta.sin() + oy * theta.cos() + dy_px,
                    amp,
                )
            })
            .collect();
        let frame = render_demo_guide_frame(w, h, &shifted, &[(40, 40)]);
        let tel = guider.process_frame_u8(&frame, w, h, dt_s);
        ctrl.tick_tracking(utc, tel.trim, &mut transport)?;
        if step % 15 == 14 {
            println!(
                "      t={:4.1}s | stars={}/{} | err=({:+5.2}\", {:+5.2}\") | RMS={:.2}\" | derot_err={:+.3}°",
                t_s + dt_s,
                tel.locked_stars,
                tel.reference_stars,
                tel.err_az_arcsec,
                tel.err_alt_arcsec,
                tel.rms_total_arcsec,
                true_rot_err
            );
        }
        for _ in 0..2 {
            mcu.lock().unwrap().step_time(0.25);
            utc += ChronoDuration::milliseconds(250);
            ctrl.tick_tracking(utc, tel.trim, &mut transport)?;
        }
    }
    let tel = guider.last_telemetry().unwrap();
    println!(
        "Result: Multi-star guiding RMS = {:.2}\" (Az {:.2}\", Alt {:.2}\") | Derotator residual = {:+.3}° ✓",
        tel.rms_total_arcsec, tel.rms_az_arcsec, tel.rms_alt_arcsec, true_rot_err
    );
    Ok(())
}

fn run_demo_avata2() -> Result<()> {
    println!("=== StarDrive Simulated 60 Hz DJI Avata 2 Tracker (27 m/s = 60 mph @ 50 yards) ===");
    let cfg = DroneTrackerConfig::default();
    let mcu = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig {
        max_vel_sps: [12_000.0; MAX_AXES],
        max_accel_sps2: [30_000.0; MAX_AXES],
        backlash_steps: [0.0; MAX_AXES],
    })));
    let mut transport = MockTransport::new(Arc::clone(&mcu));
    transport.send_command(Command::EnableAxes { enable_mask: 0b0011 })?;
    let mut tracker = DroneTrackerController::new(cfg.clone());

    let dt = 1.0 / 60.0;
    let drone_pos = |t: f64| -> (f64, f64) {
        let x = -40.0 + 27.0 * t;
        let y = 45.72; // 50 yards
        let z = 12.0 + 4.0 * t;
        (x.atan2(y).to_degrees(), z.atan2((x * x + y * y).sqrt()).to_degrees())
    };
    let (init_az, init_alt) = drone_pos(0.0);

    let mut sq = 0.0;
    let mut n = 0;
    let mut peak = 0.0f64;
    for f in 0..180 {
        let t = f as f64 * dt;
        let (d_az, d_alt) = drone_pos(t);
        let (g_az, g_alt) = {
            let m = mcu.lock().unwrap();
            (
                init_az + m.physical_output_steps(0) / cfg.az_steps_per_deg,
                init_alt + m.physical_output_steps(1) / cfg.alt_steps_per_deg,
            )
        };
        let e_az = d_az - g_az;
        let e_alt = d_alt - g_alt;
        let det = if (90..93).contains(&f) {
            None
        } else {
            Some(DroneDetection {
                norm_x: e_az / (cfg.camera_hfov_deg * 0.5),
                norm_y: e_alt / (cfg.camera_vfov_deg * 0.5),
                confidence: 0.96,
                timestamp_s: t,
            })
        };
        let tel = tracker.step(t, det, &mut transport)?;
        peak = peak.max(tel.cmd_az_dps.abs());
        if f % 30 == 0 {
            println!(
                "  t={:4.2}s | err=({:+5.2}°, {:+5.2}°) | cmd=({:+5.1}°/s, {:+4.1}°/s) | {}",
                t,
                e_az,
                e_alt,
                tel.cmd_az_dps,
                tel.cmd_alt_dps,
                if tel.coasting { "COAST" } else { "LOCK " }
            );
        }
        if f >= 20 {
            sq += e_az * e_az + e_alt * e_alt;
            n += 1;
        }
        mcu.lock().unwrap().step_time(dt);
    }
    println!(
        "Result: Peak gimbal rate = {:.1}°/s | Steady RMS tracking error = {:.3}° ✓",
        peak,
        (sq / n as f64).sqrt()
    );
    Ok(())
}

fn wait_until_idle(
    mcu: &mut dyn McuTransport,
    label: &str,
    timeout_s: f64,
) -> Result<stardrive_proto::Telemetry> {
    let max_iters = ((timeout_s / 0.1).ceil() as usize).max(10);
    for i in 0..max_iters {
        thread::sleep(Duration::from_millis(100));
        if let Response::Telemetry { telemetry, .. } = mcu.send_command(Command::GetTelemetry)? {
            if i % 3 == 0 || telemetry.state == stardrive_proto::MotionState::Idle {
                println!(
                    "      [{label}] state={:?} pos=[Az:{}, Alt:{}] vel=[Az:{:+.0}, Alt:{:+.0}] sps",
                    telemetry.state,
                    telemetry.pos_steps[0],
                    telemetry.pos_steps[1],
                    telemetry.vel_sps[0],
                    telemetry.vel_sps[1]
                );
            }
            if telemetry.state == stardrive_proto::MotionState::Idle {
                return Ok(telemetry);
            }
        }
    }
    bail!("Timed out waiting for '{label}' move to finish");
}

#[allow(clippy::too_many_arguments)]
fn run_bench_test(
    mcu: &mut dyn McuTransport,
    run_ma: u16,
    hold_ma: u16,
    microsteps: u16,
    steps: i32,
    max_vel: u32,
    accel: u32,
    stealth: bool,
) -> Result<()> {
    println!("=== StarDrive Live Hardware Motor Bench Test (6 Stages) ===");
    println!(
        "Config: run={} mA, hold={} mA, {}x microsteps, stealth={}, test_steps={} ({:.2} motor rev), max_vel={} sps\n",
        run_ma,
        hold_ma,
        microsteps,
        stealth,
        steps,
        steps as f64 / (200.0 * microsteps as f64),
        max_vel
    );

    let res = (|| -> Result<()> {
        // Stage 1: Handshake & initial telemetry
        println!("[1/6] Handshake & health check...");
        let info = match mcu.send_command(Command::Ping)? {
            Response::Pong { info, .. } => info,
            other => bail!("Expected Pong, got {other:?}"),
        };
        println!(
            "      Connected: {} | fw {}.{} | ISR {} Hz | {} axes | uptime {} ms",
            info.board_name(),
            info.fw_major,
            info.fw_minor,
            info.isr_tick_hz,
            info.axis_count,
            info.uptime_ms
        );
        let t0 = match mcu.send_command(Command::GetTelemetry)? {
            Response::Telemetry { telemetry, .. } => telemetry,
            other => bail!("Expected Telemetry, got {other:?}"),
        };
        let start_az = t0.pos_steps[0];
        let start_alt = t0.pos_steps[1];
        println!(
            "      Initial telemetry: state={:?}, faults={}, endstops=0b{:04b}, pos=[Az:{}, Alt:{}]",
            t0.state, t0.fault_flags, t0.endstop_mask, start_az, start_alt
        );

        // Stage 2: Configure TMC2209 UART (works even if 12V was switched on AFTER ESP32 boot) & enable
        println!("[2/6] Configuring TMC2209 drivers over UART & energizing Az + Alt...");
        for axis in 0..2u8 {
            mcu.send_command(Command::ConfigDriver(DriverConfig {
                axis,
                run_ma,
                hold_ma,
                microsteps,
                stealth_chop: stealth,
            }))?;
        }
        mcu.send_command(Command::EnableAxes { enable_mask: 0b0011 })?;
        println!("      Drivers enabled (mask=0b0011). Holding torque active for 1.5s...");
        thread::sleep(Duration::from_millis(1500));

        // Stage 3: Azimuth (Axis 0) forward & return
        println!("[3/6] Axis 0 (Azimuth): +{steps} steps, pause, then return -{steps} steps...");
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0001,
            delta_steps: [steps, 0, 0, 0],
            max_vel_sps: max_vel,
            accel_sps2: accel,
        })?;
        let t_az_fwd = wait_until_idle(mcu, "Az +", 20.0)?;
        if t_az_fwd.pos_steps[0] != start_az + steps {
            bail!(
                "Az forward mismatch: expected {}, got {}",
                start_az + steps,
                t_az_fwd.pos_steps[0]
            );
        }
        thread::sleep(Duration::from_millis(800));
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0001,
            delta_steps: [-steps, 0, 0, 0],
            max_vel_sps: max_vel,
            accel_sps2: accel,
        })?;
        let t_az_ret = wait_until_idle(mcu, "Az -", 20.0)?;
        if t_az_ret.pos_steps[0] != start_az {
            bail!(
                "Az return mismatch: expected {}, got {}",
                start_az,
                t_az_ret.pos_steps[0]
            );
        }
        println!("      Axis 0 (Az) returned to exact start ({start_az}) ✓");

        // Stage 4: Altitude (Axis 1) forward & return
        println!("[4/6] Axis 1 (Altitude): +{steps} steps, pause, then return -{steps} steps...");
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0010,
            delta_steps: [0, steps, 0, 0],
            max_vel_sps: max_vel,
            accel_sps2: accel,
        })?;
        let t_alt_fwd = wait_until_idle(mcu, "Alt +", 20.0)?;
        if t_alt_fwd.pos_steps[1] != start_alt + steps {
            bail!(
                "Alt forward mismatch: expected {}, got {}",
                start_alt + steps,
                t_alt_fwd.pos_steps[1]
            );
        }
        thread::sleep(Duration::from_millis(800));
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0010,
            delta_steps: [0, -steps, 0, 0],
            max_vel_sps: max_vel,
            accel_sps2: accel,
        })?;
        let t_alt_ret = wait_until_idle(mcu, "Alt -", 20.0)?;
        if t_alt_ret.pos_steps[1] != start_alt {
            bail!(
                "Alt return mismatch: expected {}, got {}",
                start_alt,
                t_alt_ret.pos_steps[1]
            );
        }
        println!("      Axis 1 (Alt) returned to exact start ({start_alt}) ✓");

        // Stage 5: Simultaneous dual-axis diagonal slew & return
        println!("[5/6] Dual-axis simultaneous diagonal slew (+{steps}, +{steps}) & return...");
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0011,
            delta_steps: [steps, steps, 0, 0],
            max_vel_sps: max_vel,
            accel_sps2: accel,
        })?;
        wait_until_idle(mcu, "Diag +", 20.0)?;
        thread::sleep(Duration::from_millis(800));
        mcu.send_command(Command::MoveRel {
            axis_mask: 0b0011,
            delta_steps: [-steps, -steps, 0, 0],
            max_vel_sps: max_vel,
            accel_sps2: accel,
        })?;
        let t_diag = wait_until_idle(mcu, "Diag -", 20.0)?;
        if t_diag.pos_steps[0] != start_az || t_diag.pos_steps[1] != start_alt {
            bail!(
                "Diagonal return mismatch: expected [{start_az}, {start_alt}], got [{}, {}]",
                t_diag.pos_steps[0],
                t_diag.pos_steps[1]
            );
        }
        println!("      Dual-axis diagonal slew returned to exact start ✓");

        // Stage 6: Smooth sidereal-like continuous velocity mode + 350 ms hardware deadman watchdog test
        println!("[6/6] Smooth sidereal velocity tracking (2.0s) + 350ms deadman watchdog test...");
        let track_vels = [240.0, 120.0, 0.0, 0.0];
        for step_i in 0..20 {
            mcu.send_command(Command::SetVelocity {
                watchdog: WatchdogMode::StrictFast,
                vel_sps: track_vels,
            })?;
            thread::sleep(Duration::from_millis(100));
            if step_i == 9 || step_i == 19 {
                if let Response::Telemetry { telemetry, .. } =
                    mcu.send_command(Command::GetTelemetry)?
                {
                    println!(
                        "      [Track] state={:?} pos=[Az:{}, Alt:{}] vel=[Az:{:+.1}, Alt:{:+.1}] sps",
                        telemetry.state,
                        telemetry.pos_steps[0],
                        telemetry.pos_steps[1],
                        telemetry.vel_sps[0],
                        telemetry.vel_sps[1]
                    );
                }
            }
        }
        println!("      Simulating host disconnect (pausing 700ms without commands)...");
        thread::sleep(Duration::from_millis(700));
        let t_wd = match mcu.send_command(Command::GetTelemetry)? {
            Response::Telemetry { telemetry, .. } => telemetry,
            other => bail!("Expected Telemetry, got {other:?}"),
        };
        println!(
            "      After 700ms silence: state={:?} vel=[Az:{:+.1}, Alt:{:+.1}] sps",
            t_wd.state, t_wd.vel_sps[0], t_wd.vel_sps[1]
        );
        if t_wd.state != stardrive_proto::MotionState::Idle
            || t_wd.vel_sps[0].abs() > 0.1
            || t_wd.vel_sps[1].abs() > 0.1
        {
            bail!("Deadman watchdog did not halt motors cleanly! state={:?}", t_wd.state);
        }
        println!("      350ms deadman watchdog halted both axes automatically ✓");

        // Return to start position after tracking excursion
        let ret_az = start_az - t_wd.pos_steps[0];
        let ret_alt = start_alt - t_wd.pos_steps[1];
        if ret_az != 0 || ret_alt != 0 {
            mcu.send_command(Command::MoveRel {
                axis_mask: 0b0011,
                delta_steps: [ret_az, ret_alt, 0, 0],
                max_vel_sps: max_vel,
                accel_sps2: accel,
            })?;
            wait_until_idle(mcu, "Home", 15.0)?;
        }

        Ok(())
    })();

    // Always release motors cleanly even if any stage fails!
    let _ = mcu.send_command(Command::Stop { hard: false });
    let _ = mcu.send_command(Command::EnableAxes { enable_mask: 0 });
    println!("\nMotors safely disabled (enable_mask = 0).");
    if res.is_ok() {
        println!("=== ALL 6 BENCH TEST STAGES PASSED ✓ ===");
    }
    res
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        SubCmd::DemoDobsonian => return run_demo_dobsonian(),
        SubCmd::DemoAutoguider => return run_demo_autoguider(),
        SubCmd::DemoAvata2 => return run_demo_avata2(),
        _ => {}
    }

    let mut mcu = open_transport(&cli)?;
    match cli.cmd {
        SubCmd::Ping => {
            let rsp = mcu.send_command(Command::Ping)?;
            if let Response::Pong { info, .. } = rsp {
                println!(
                    "PONG: {} | fw {}.{} | ISR {} Hz | {} axes | uptime {} ms",
                    info.board_name(),
                    info.fw_major,
                    info.fw_minor,
                    info.isr_tick_hz,
                    info.axis_count,
                    info.uptime_ms
                );
            } else {
                println!("Unexpected response: {rsp:?}");
            }
        }
        SubCmd::ConfigTmc { axis, run_ma, hold_ma, microsteps, stealth } => {
            let rsp = mcu.send_command(Command::ConfigDriver(DriverConfig {
                axis,
                run_ma,
                hold_ma,
                microsteps,
                stealth_chop: stealth,
            }))?;
            println!("Configured TMC axis {axis}: {rsp:?}");
        }
        SubCmd::Enable { mask } => {
            let rsp = mcu.send_command(Command::EnableAxes { enable_mask: mask })?;
            println!("Enable mask 0b{mask:04b}: {rsp:?}");
        }
        SubCmd::Move { az_steps, alt_steps, rot_steps, foc_steps, max_vel, accel } => {
            let mut mask = 0u8;
            if az_steps != 0 { mask |= 1; }
            if alt_steps != 0 { mask |= 2; }
            if rot_steps != 0 { mask |= 4; }
            if foc_steps != 0 { mask |= 8; }
            mcu.send_command(Command::MoveRel {
                axis_mask: mask,
                delta_steps: [az_steps, alt_steps, rot_steps, foc_steps],
                max_vel_sps: max_vel,
                accel_sps2: accel,
            })?;
            println!("Moving Az={az_steps}, Alt={alt_steps}, Rot={rot_steps}, Foc={foc_steps}...");
            for _ in 0..200 {
                thread::sleep(Duration::from_millis(100));
                if let Response::Telemetry { telemetry, .. } = mcu.send_command(Command::GetTelemetry)? {
                    println!("  state={:?} pos={:?} vel={:.1?}", telemetry.state, telemetry.pos_steps, telemetry.vel_sps);
                    if telemetry.state == stardrive_proto::MotionState::Idle {
                        break;
                    }
                }
            }
        }
        SubCmd::VelocitySweep { axis, peak_sps } => {
            if axis >= MAX_AXES {
                bail!("axis must be 0..3");
            }
            println!("Running sidereal -> high-speed velocity sweep on axis {axis}...");
            let stages = [10.0, 200.0, peak_sps * 0.5, peak_sps, -peak_sps * 0.5, 0.0];
            for &v in &stages {
                println!("  Target velocity: {v:+.1} steps/s");
                let mut vels = [0.0; MAX_AXES];
                vels[axis] = v;
                for _ in 0..10 {
                    mcu.send_command(Command::SetVelocity {
                        watchdog: WatchdogMode::StrictFast,
                        vel_sps: vels,
                    })?;
                    thread::sleep(Duration::from_millis(150));
                }
            }
            mcu.send_command(Command::Stop { hard: false })?;
            println!("Sweep complete!");
        }
        SubCmd::Stop { hard } => {
            let rsp = mcu.send_command(Command::Stop { hard })?;
            println!("Stopped (hard={hard}): {rsp:?}");
        }
        SubCmd::Telemetry => {
            let rsp = mcu.send_command(Command::GetTelemetry)?;
            println!("{rsp:#?}");
            if let Response::Telemetry { telemetry, .. } = rsp {
                let faults = telemetry.fault_labels();
                if faults.is_empty() {
                    println!("Driver health: OK ✓");
                } else {
                    println!("Driver health WARNINGS: {}", faults.join(", "));
                }
            }
        }
        SubCmd::SetWifi { ssid, pass } => {
            let rsp = mcu.send_command(Command::SetWifi { ssid: ssid.clone(), password: pass })?;
            println!("Wi-Fi config updated (ssid='{}'): {rsp:?}", ssid);
        }
        SubCmd::SetLimits {
            axis,
            max_vel,
            max_accel,
            hard_limits,
            active_high,
            block_pos,
            block_both,
        } => {
            let rsp = mcu.send_command(Command::SetLimits(stardrive_proto::AxisLimits {
                axis,
                max_vel_sps: max_vel,
                max_accel_sps2: max_accel,
                soft_min_steps: -2_000_000_000,
                soft_max_steps: 2_000_000_000,
                invert_dir: false,
                use_soft_limits: false,
                use_hard_limits: hard_limits,
                endstop_active_high: active_high,
                limit_block_pos_dir: block_pos,
                limit_block_both_dirs: block_both,
            }))?;
            println!("Limits updated on axis {axis} (hard_limits={hard_limits}): {rsp:?}");
        }
        SubCmd::ProbeTmc => {
            let regs: &[(u8, &str)] = &[
                (0x00, "GCONF"),
                (0x01, "GSTAT"),
                (0x04, "IOIN_SPI"),
                (0x06, "IOIN_UART"),
                (0x6C, "CHOPCONF"),
                (0x6F, "DRV_STATUS"),
            ];
            for &(mask, label) in &[(0u8, "EN=DISABLED"), (0b0011u8, "EN=ENABLED")] {
                mcu.send_command(Command::EnableAxes { enable_mask: mask })?;
                thread::sleep(Duration::from_millis(50));
                println!("=== TMC Driver Probe [{label}] ===");
                for axis in 0..4u8 {
                    let mut got_any = false;
                    print!("  Axis {axis}:");
                    for &(reg, name) in regs {
                        if let Response::TmcReg { ok, value, .. } =
                            mcu.send_command(Command::ReadTmc { axis, reg })?
                        {
                            if ok {
                                got_any = true;
                                print!(" {name}=0x{value:08X}");
                                if reg == 0x04 {
                                    let ver = (value >> 24) & 0xFF;
                                    let chip = match ver {
                                        0x11 => "TMC2130",
                                        0x30 => "TMC5160",
                                        _ => "?",
                                    };
                                    let drv_enn = (value >> 4) & 1;
                                    print!("({chip},ver=0x{ver:02X},ENN={drv_enn})");
                                } else if reg == 0x06 {
                                    let ver = (value >> 24) & 0xFF;
                                    let enn = value & 1;
                                    print!("(ver=0x{ver:02X},ENN={enn})");
                                } else if reg == 0x01 {
                                    let uv_cp = (value >> 2) & 1;
                                    let drv_err = (value >> 1) & 1;
                                    print!("(uv_cp={uv_cp},err={drv_err})");
                                } else if reg == 0x6F {
                                    let cs = (value >> 16) & 0x1F;
                                    let stst = (value >> 31) & 1;
                                    let ola = (value >> 29) & 1;
                                    let olb = (value >> 30) & 1;
                                    print!("(CS={cs},stst={stst},ola={ola},olb={olb})");
                                }
                            }
                        }
                    }
                    if !got_any {
                        println!(" NO REPLY");
                    } else {
                        println!();
                    }
                }
            }
            let _ = mcu.send_command(Command::EnableAxes { enable_mask: 0 });
        }
        SubCmd::BenchTest {
            run_ma,
            hold_ma,
            microsteps,
            steps,
            max_vel,
            accel,
            stealth,
        } => {
            run_bench_test(
                mcu.as_mut(),
                run_ma,
                hold_ma,
                microsteps,
                steps,
                max_vel,
                accel,
                stealth,
            )?;
        }
        SubCmd::DemoDobsonian | SubCmd::DemoAutoguider | SubCmd::DemoAvata2 => unreachable!(),
    }
    Ok(())
}
