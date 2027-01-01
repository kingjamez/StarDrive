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
use stardrive_mount::{
    calibrate_from_wiggle_solves,
    kinematics::{rot_enu_from_eq, rot_mount_from_enu},
    AxisCalMeasurement, EquatorialCoord, GotoConfig, GotoPhase, GuideVelocityTrim, MountController,
    ObserverLocation, WiggleCalibrationInput,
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
    /// Execute a relative microstep move and monitor live telemetry until idle.
    Move {
        #[arg(long, default_value_t = 0)]
        az_steps: i32,
        #[arg(long, default_value_t = 0)]
        alt_steps: i32,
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
    /// Run a full simulated Dobsonian 15s 3D tilted-lawn self-calibration + encoder-free GoTo + tracking demo!
    DemoDobsonian,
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

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        SubCmd::DemoDobsonian => return run_demo_dobsonian(),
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
        SubCmd::Move { az_steps, alt_steps, max_vel, accel } => {
            let mut mask = 0u8;
            if az_steps != 0 { mask |= 1; }
            if alt_steps != 0 { mask |= 2; }
            mcu.send_command(Command::MoveRel {
                axis_mask: mask,
                delta_steps: [az_steps, alt_steps, 0, 0],
                max_vel_sps: max_vel,
                accel_sps2: accel,
            })?;
            println!("Moving Az={az_steps}, Alt={alt_steps}...");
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
        }
        SubCmd::DemoDobsonian | SubCmd::DemoAvata2 => unreachable!(),
    }
    Ok(())
}
