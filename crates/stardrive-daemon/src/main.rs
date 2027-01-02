//! StarDrive Headless Any-Linux Daemon (`stardrive-daemon`)
//!
//! Runs identically on Raspberry Pi 3/4/5, BigTreeTech Pi v1.2.1 (Allwinner H616 ARM64),
//! x86 Linux mini-PCs, or macOS.
//!
//! Connects to any StarDrive MCU board (BTT E3 RRF v1.1 via USB-Serial, FYSETC E4 via USB/UDP,
//! or built-in `--sim` MockMCU), runs continuous background sidereal tracking & watchdog heartbeats,
//! and serves a clean REST JSON API (:8080) + Meade LX200 TCP bridge (:4030) for SkySafari/StarTrack!

mod mode5;

use anyhow::{Context, Result};
use axum::{
    extract::{Query, State},
    http::{header, StatusCode},
    response::{Html, IntoResponse},
    routing::{get, post},
    Json, Router,
};
use chrono::{DateTime, Utc};
use clap::Parser;
use mode5::{CatalogEntryView, Mode5Engine, WideSolveSummary};
use serde::{Deserialize, Serialize};
use stardrive_cam::{
    discover_all_cameras, encode_stretched_bmp, open_camera, AstroCamera, CameraDescriptor,
    ExposureSettings, GrayFrame,
};
use stardrive_drone::{DroneDetection, DroneTrackTelemetry, DroneTrackerConfig, DroneTrackerController};
use stardrive_guider::{
    calibrate_guide_camera, detect_guide_stars_u8, AutoGuider, GuideCameraCalibration, GuideStar,
    GuiderConfig, GuiderState, GuiderTelemetry, StarDetectConfig,
};
use stardrive_mount::{
    EquatorialCoord, GotoConfig, GotoPhase, GuideVelocityTrim, MountCalibration, MountController,
    MountStatus, ObserverLocation,
};
use stardrive_proto::{
    transport::MockTransport, Command, DriverConfig, McuTransport, MockMcu, MockMcuConfig,
    PongInfo, Response, SerialTransport, Telemetry, UdpTransport, WatchdogMode, MAX_AXES,
};
use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Mutex,
};
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tracing::{error, info, warn};

const INDEX_HTML: &str = include_str!("../static/index.html");

#[derive(Parser, Debug)]
#[command(name = "stardrive-daemon", about = "StarDrive Klipper-style Az/El mount & drone tracker daemon")]
struct Args {
    /// Path to TOML configuration file (optional; defaults to standard Dobsonian settings).
    #[arg(long)]
    config: Option<PathBuf>,

    /// USB-Serial device path (e.g. /dev/ttyACM0 or /dev/serial/by-id/...).
    #[arg(long)]
    serial: Option<String>,

    /// Serial baud rate (default 115200; USB CDC ignores baud and runs at full USB speed).
    #[arg(long, default_value_t = 115200)]
    baud: u32,

    /// Wi-Fi UDP MCU address (e.g. 192.168.4.1:4040 for ESP32 FYSETC E4 / MKS TinyBee).
    #[arg(long)]
    udp: Option<String>,

    /// Run against the built-in physics-accurate MockMCU simulator (no hardware required!).
    #[arg(long)]
    sim: bool,

    /// HTTP REST API bind address (default 0.0.0.0:8080).
    #[arg(long, default_value = "0.0.0.0:8080")]
    http: String,

    /// Meade LX200 TCP bridge bind address for SkySafari / StarTrack (default 0.0.0.0:4030).
    #[arg(long, default_value = "0.0.0.0:4030")]
    lx200: String,

    /// Optional Narrow Guide Camera ID for Mode 4 / Mode 5 (e.g. csi:0, csi:1, zwo:0, svbony:0, sim:guide).
    #[arg(long)]
    guide_cam: Option<String>,

    /// Optional Wide Plate-Solve Camera ID for Mode 5 (e.g. csi:0, zwo:1, sim:wide).
    #[arg(long)]
    wide_cam: Option<String>,

    /// Default guide camera exposure in milliseconds.
    #[arg(long, default_value_t = 500.0)]
    guide_exp_ms: f64,

    /// Default guide camera gain (0..600).
    #[arg(long, default_value_t = 220)]
    guide_gain: i32,

    /// Optional path to StarTrack `.stdb` offline star pattern database for Mode 5 standalone plate solving.
    #[arg(long)]
    stdb: Option<PathBuf>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct DaemonConfigFile {
    #[serde(default)]
    observer: ObserverLocation,
    #[serde(default)]
    calibration: MountCalibration,
    #[serde(default)]
    goto: GotoConfig,
    #[serde(default)]
    guider: GuiderConfig,
    #[serde(default)]
    drone: DroneTrackerConfig,
    #[serde(default)]
    drivers: Vec<DriverConfig>,
}

impl Default for DaemonConfigFile {
    fn default() -> Self {
        Self {
            observer: ObserverLocation::default(),
            calibration: MountCalibration::default(),
            goto: GotoConfig::default(),
            guider: GuiderConfig::default(),
            drone: DroneTrackerConfig::default(),
            drivers: vec![
                DriverConfig { axis: 0, run_ma: 850, hold_ma: 400, microsteps: 64, stealth_chop: true },
                DriverConfig { axis: 1, run_ma: 850, hold_ma: 400, microsteps: 64, stealth_chop: true },
            ],
        }
    }
}

#[derive(Debug, Clone, Serialize)]
struct GuideGraphPoint {
    az: f64,
    alt: f64,
    rot: f64,
}

#[derive(Default)]
struct CameraSlotRuntime {
    camera_id: Option<String>,
    stop_flag: Option<Arc<AtomicBool>>,
    last_frame: Option<GrayFrame>,
    last_stars: Vec<GuideStar>,
}

struct SharedState {
    mcu: Box<dyn McuTransport>,
    mock_ref: Option<Arc<Mutex<MockMcu>>>,
    pong: Option<PongInfo>,
    mount: MountController,
    guider_cfg: GuiderConfig,
    guider: Option<AutoGuider>,
    guide_graph: VecDeque<GuideGraphPoint>,
    guide_cam: Arc<Mutex<CameraSlotRuntime>>,
    wide_cam: Arc<Mutex<CameraSlotRuntime>>,
    mode5: Option<Arc<Mode5Engine>>,
    last_wide_solve: Option<WideSolveSummary>,
    guider_cal_status: Option<String>,
    drone: DroneTrackerController,
    pending_guide_trim: GuideVelocityTrim,
    last_guide_trim_utc: Option<DateTime<Utc>>,
    last_drone_tel: Option<DroneTrackTelemetry>,
}

#[derive(Serialize)]
struct StatusResponse {
    mcu_info: Option<PongInfo>,
    mcu_telemetry: Option<Telemetry>,
    mount: MountStatus,
    calibration: MountCalibration,
    guider_calibration: Option<GuideCameraCalibration>,
    guider: Option<GuiderTelemetry>,
    guider_cal_status: Option<String>,
    mode5_solver_ready: bool,
    last_wide_solve: Option<WideSolveSummary>,
    drone: Option<DroneTrackTelemetry>,
}

#[derive(Deserialize)]
struct EnableReq {
    enable_mask: u8,
}

#[derive(Deserialize)]
struct VelocityReq {
    vel_sps: [f64; MAX_AXES],
    #[serde(default)]
    sidereal_coast: bool,
}

#[derive(Deserialize)]
struct MoveRelReq {
    axis_mask: u8,
    delta_steps: [i32; MAX_AXES],
    max_vel_sps: u32,
    accel_sps2: u32,
}

#[derive(Deserialize)]
struct StopReq {
    #[serde(default)]
    hard: bool,
}

#[derive(Deserialize)]
struct GotoReq {
    ra_deg: f64,
    dec_deg: f64,
}

#[derive(Deserialize)]
struct PlateSolveReq {
    ra_deg: f64,
    dec_deg: f64,
}

#[derive(Deserialize)]
struct GuiderCalibrateReq {
    az_nudge_deg: f64,
    az_shift_px: [f64; 2],
    alt_nudge_deg: f64,
    alt_shift_px: [f64; 2],
    #[serde(default = "default_guide_w")]
    width: usize,
    #[serde(default = "default_guide_h")]
    height: usize,
}

fn default_guide_w() -> usize {
    640
}

fn default_guide_h() -> usize {
    480
}

#[derive(Deserialize)]
struct GuiderLockReq {
    #[serde(default)]
    stars: Option<Vec<GuideStar>>,
    #[serde(default)]
    frame_u8: Option<Vec<u8>>,
    #[serde(default = "default_guide_w")]
    width: usize,
    #[serde(default = "default_guide_h")]
    height: usize,
}

#[derive(Serialize)]
struct GuiderLockResp {
    locked_stars: usize,
}

#[derive(Deserialize)]
struct GuiderFrameReq {
    #[serde(default)]
    stars: Option<Vec<GuideStar>>,
    #[serde(default)]
    frame_u8: Option<Vec<u8>>,
    #[serde(default = "default_guide_w")]
    width: usize,
    #[serde(default = "default_guide_h")]
    height: usize,
    #[serde(default = "default_guide_dt")]
    dt_s: f64,
}

fn default_guide_dt() -> f64 {
    0.5
}

#[derive(Serialize)]
struct GuiderStatusResp {
    calibrated: bool,
    calibration: Option<GuideCameraCalibration>,
    telemetry: Option<GuiderTelemetry>,
}

#[derive(Serialize)]
struct CamerasResp {
    discovered: Vec<CameraDescriptor>,
    guide_camera_id: Option<String>,
    wide_camera_id: Option<String>,
}

#[derive(Deserialize)]
struct AssignCameraReq {
    role: String, // "guide" or "wide"
    camera_id: String,
    #[serde(default = "default_exp_ms")]
    exposure_ms: f64,
    #[serde(default = "default_gain")]
    gain: i32,
    #[serde(default = "default_bin")]
    bin: u8,
}

fn default_exp_ms() -> f64 { 500.0 }
fn default_gain() -> i32 { 220 }
fn default_bin() -> u8 { 1 }

#[derive(Deserialize)]
struct PreviewQuery {
    #[serde(default)]
    red: Option<u8>,
}

#[derive(Serialize)]
struct GuiderHistoryResp {
    points: Vec<GuideGraphPoint>,
    guide_stars: Vec<GuideStar>,
    guide_width: usize,
    guide_height: usize,
    wide_stars: Vec<GuideStar>,
    wide_width: usize,
    wide_height: usize,
}

async fn ui_index() -> Html<&'static str> {
    Html(INDEX_HTML)
}

fn start_camera_slot_worker(
    state: Arc<Mutex<SharedState>>,
    slot: Arc<Mutex<CameraSlotRuntime>>,
    is_guide: bool,
    camera_id: String,
    settings: ExposureSettings,
) -> Result<()> {
    // Stop any previous worker on this slot
    {
        let mut s = slot.lock().unwrap();
        if let Some(flag) = s.stop_flag.take() {
            flag.store(true, Ordering::Relaxed);
        }
        s.camera_id = None;
        s.last_frame = None;
        s.last_stars.clear();
    }

    if camera_id.trim().is_empty() {
        return Ok(());
    }

    let mut cam: Box<dyn AstroCamera> = open_camera(&camera_id, settings.clone())?;
    let stop_flag = Arc::new(AtomicBool::new(false));
    {
        let mut s = slot.lock().unwrap();
        s.camera_id = Some(camera_id.clone());
        s.stop_flag = Some(Arc::clone(&stop_flag));
    }

    let role_lbl = if is_guide { "guide" } else { "wide" };
    info!("Started {role_lbl} camera worker on '{camera_id}' ({:.0}ms, gain {})", settings.exposure_ms, settings.gain);

    std::thread::spawn(move || {
        let mut last_t = Instant::now();
        let det_cfg = StarDetectConfig::default();
        while !stop_flag.load(Ordering::Relaxed) {
            match cam.capture_gray8() {
                Ok(frame) => {
                    let dt_s = last_t.elapsed().as_secs_f64().clamp(0.05, 5.0);
                    last_t = Instant::now();
                    let stars = detect_guide_stars_u8(&frame.data, frame.width, frame.height, &det_cfg);
                    let frame_for_solve = if !is_guide { Some(frame.clone()) } else { None };
                    {
                        let mut s = slot.lock().unwrap();
                        s.last_frame = Some(frame);
                        s.last_stars = stars.clone();
                    }
                    if is_guide {
                        let mut g = state.lock().unwrap();
                        let tel_opt = if let Some(ref mut guider) = g.guider {
                            if guider.state() != GuiderState::Idle {
                                Some(guider.process_stars(&stars, dt_s))
                            } else {
                                None
                            }
                        } else {
                            None
                        };
                        if let Some(tel) = tel_opt {
                            g.pending_guide_trim = tel.trim;
                            g.last_guide_trim_utc = Some(Utc::now());
                            if g.guide_graph.len() >= 60 {
                                g.guide_graph.pop_front();
                            }
                            g.guide_graph.push_back(GuideGraphPoint {
                                az: tel.err_az_arcsec,
                                alt: tel.err_alt_arcsec,
                                rot: tel.err_rot_deg,
                            });
                        }
                    } else if let Some(wf) = frame_for_solve {
                        // Mode 5 Standalone Wide-Camera Auto Plate Solve whenever mount awaits a GoTo hop solve!
                        let maybe_solver = {
                            let g = state.lock().unwrap();
                            if g.mount.status().phase == GotoPhase::AwaitingPlateSolve {
                                g.mode5.as_ref().map(Arc::clone)
                            } else {
                                None
                            }
                        };
                        if let Some(engine) = maybe_solver {
                            let summary = engine.solve_wide_frame(&wf, None);
                            let mut g = state.lock().unwrap();
                            g.last_wide_solve = Some(summary.clone());
                            if summary.solved {
                                let solved_eq = EquatorialCoord::new(summary.ra_deg, summary.dec_deg);
                                let SharedState { ref mut mount, ref mut mcu, .. } = *g;
                                if let Ok(ms) = mount.on_plate_solve(solved_eq, Utc::now(), mcu.as_mut()) {
                                    info!("Mode 5 Wide solve fed GoTo: phase={:?} err={:.4}°", ms.phase, ms.last_error_deg);
                                }
                            }
                        }
                    }
                }
                Err(e) => {
                    warn!("{role_lbl} camera capture error ({camera_id}): {e}");
                    std::thread::sleep(Duration::from_millis(500));
                }
            }
            // Pace simulator cameras smoothly to configured exposure cadence
            if camera_id.starts_with("sim:") {
                let sleep_ms = (settings.exposure_ms as u64).clamp(150, 2000);
                std::thread::sleep(Duration::from_millis(sleep_ms));
            }
        }
        info!("Stopped {role_lbl} camera worker '{camera_id}'");
    });

    Ok(())
}

async fn api_cameras(State(st): State<Arc<Mutex<SharedState>>>) -> Json<CamerasResp> {
    let (guide_id, wide_id) = {
        let g = st.lock().unwrap();
        let gi = g.guide_cam.lock().unwrap().camera_id.clone();
        let wi = g.wide_cam.lock().unwrap().camera_id.clone();
        (gi, wi)
    };
    Json(CamerasResp {
        discovered: discover_all_cameras(),
        guide_camera_id: guide_id,
        wide_camera_id: wide_id,
    })
}

async fn api_cameras_assign(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<AssignCameraReq>,
) -> StatusCode {
    let is_guide = req.role != "wide";
    let slot = {
        let g = st.lock().unwrap();
        if is_guide { Arc::clone(&g.guide_cam) } else { Arc::clone(&g.wide_cam) }
    };
    let settings = ExposureSettings {
        exposure_ms: req.exposure_ms,
        gain: req.gain,
        bin: req.bin,
        width: 0,
        height: 0,
        hardware_trigger: false,
    };
    match start_camera_slot_worker(Arc::clone(&st), slot, is_guide, req.camera_id, settings) {
        Ok(_) => StatusCode::OK,
        Err(e) => {
            warn!("Camera assign error: {e}");
            StatusCode::BAD_REQUEST
        }
    }
}

async fn render_slot_preview(slot: Arc<Mutex<CameraSlotRuntime>>, night_red: bool) -> impl IntoResponse {
    let maybe_frame = slot.lock().unwrap().last_frame.clone();
    if let Some(frame) = maybe_frame {
        let bmp = encode_stretched_bmp(&frame, night_red);
        ([(header::CONTENT_TYPE, "image/bmp"), (header::CACHE_CONTROL, "no-store")], bmp).into_response()
    } else {
        StatusCode::NO_CONTENT.into_response()
    }
}

async fn api_guide_preview(
    State(st): State<Arc<Mutex<SharedState>>>,
    Query(q): Query<PreviewQuery>,
) -> impl IntoResponse {
    let slot = Arc::clone(&st.lock().unwrap().guide_cam);
    render_slot_preview(slot, q.red.unwrap_or(1) != 0).await
}

async fn api_wide_preview(
    State(st): State<Arc<Mutex<SharedState>>>,
    Query(q): Query<PreviewQuery>,
) -> impl IntoResponse {
    let slot = Arc::clone(&st.lock().unwrap().wide_cam);
    render_slot_preview(slot, q.red.unwrap_or(1) != 0).await
}

async fn api_guider_autostart(
    State(st): State<Arc<Mutex<SharedState>>>,
) -> Result<Json<GuiderLockResp>, StatusCode> {
    let (stars, w, h) = {
        let g = st.lock().unwrap();
        let slot = g.guide_cam.lock().unwrap();
        let (w, h) = slot.last_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((320, 240));
        (slot.last_stars.clone(), w, h)
    };
    let mut g = st.lock().unwrap();
    if g.guider.is_none() {
        // Default nominal 2.0"/px upright guide calibration (refined anytime via /api/guider/calibrate)
        let cal = calibrate_guide_camera(0.02, (36.0, 0.0), 0.02, (0.0, 36.0))
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        g.guider = Some(AutoGuider::new(g.guider_cfg.clone(), cal, w, h));
    }
    g.guide_graph.clear();
    let locked_stars = g.guider.as_mut().unwrap().lock_stars(stars);
    info!("Autoguider autostart locked onto {locked_stars} live stars");
    Ok(Json(GuiderLockResp { locked_stars }))
}

async fn api_guider_lock_live(
    State(st): State<Arc<Mutex<SharedState>>>,
) -> Result<Json<GuiderLockResp>, StatusCode> {
    api_guider_autostart(State(st)).await
}

async fn api_guider_history(State(st): State<Arc<Mutex<SharedState>>>) -> Json<GuiderHistoryResp> {
    let g = st.lock().unwrap();
    let gs = g.guide_cam.lock().unwrap();
    let ws = g.wide_cam.lock().unwrap();
    let (gw, gh) = gs.last_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((320, 240));
    let (ww, wh) = ws.last_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((640, 480));
    Json(GuiderHistoryResp {
        points: g.guide_graph.iter().cloned().collect(),
        guide_stars: gs.last_stars.clone(),
        guide_width: gw,
        guide_height: gh,
        wide_stars: ws.last_stars.clone(),
        wide_width: ww,
        wide_height: wh,
    })
}

fn median_star_shift(before: &[GuideStar], after: &[GuideStar]) -> Option<(f64, f64)> {
    let mut dxs = Vec::new();
    let mut dys = Vec::new();
    for b in before {
        let mut best: Option<(f64, f64, f64)> = None;
        for a in after {
            let dx = a.x - b.x;
            let dy = a.y - b.y;
            let d2 = dx * dx + dy * dy;
            if d2 <= 90.0 * 90.0 && best.map_or(true, |cur| d2 < cur.2) {
                best = Some((dx, dy, d2));
            }
        }
        if let Some((dx, dy, _)) = best {
            dxs.push(dx);
            dys.push(dy);
        }
    }
    if dxs.is_empty() {
        return None;
    }
    dxs.sort_by(|a, b| a.total_cmp(b));
    dys.sort_by(|a, b| a.total_cmp(b));
    Some((dxs[dxs.len() / 2], dys[dys.len() / 2]))
}

/// Real PHD2-style 2-axis automated OAG/finder guide-camera calibration:
/// nudges Az +0.025° -> measures star pixel shift -> returns -> nudges Alt +0.025° -> measures shift -> returns -> locks!
async fn api_guider_auto_calibrate(
    State(st): State<Arc<Mutex<SharedState>>>,
) -> Result<Json<GuideCameraCalibration>, StatusCode> {
    let nudge_deg = 0.025_f64;
    let (is_sim_cam, cal_mount, guide_slot, w, h, stars0) = {
        let mut g = st.lock().unwrap();
        g.guider_cal_status = Some("Calibrating guide camera: measuring baseline stars...".to_string());
        let gs = g.guide_cam.lock().unwrap();
        let is_sim = gs.camera_id.as_deref().unwrap_or("").starts_with("sim:");
        let (w, h) = gs.last_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((320, 240));
        (
            is_sim,
            g.mount.calibration.clone(),
            Arc::clone(&g.guide_cam),
            w,
            h,
            gs.last_stars.clone(),
        )
    };

    if stars0.is_empty() {
        st.lock().unwrap().guider_cal_status = Some("Calibration failed: no stars detected in guide camera".to_string());
        return Err(StatusCode::PRECONDITION_FAILED);
    }

    let az_steps = (nudge_deg * cal_mount.az_steps_per_deg * cal_mount.az_polarity).round() as i32;
    let alt_steps = (nudge_deg * cal_mount.alt_steps_per_deg * cal_mount.alt_polarity).round() as i32;

    // Helper to execute a small calibration nudge and wait for MCU settle + fresh guide stars
    let run_nudge = |st_arc: Arc<Mutex<SharedState>>, slot_arc: Arc<Mutex<CameraSlotRuntime>>, az_s: i32, alt_s: i32| async move {
        {
            let mut g = st_arc.lock().unwrap();
            let mask = (if az_s != 0 { 1 } else { 0 }) | (if alt_s != 0 { 2 } else { 0 });
            if mask != 0 {
                let _ = g.mcu.send_command(Command::EnableAxes { enable_mask: 0b0011 });
                let _ = g.mcu.send_command(Command::MoveRel {
                    axis_mask: mask,
                    delta_steps: [az_s, alt_s, 0, 0],
                    max_vel_sps: 2000,
                    accel_sps2: 6000,
                });
            }
        }
        tokio::time::sleep(Duration::from_millis(900)).await;
        slot_arc.lock().unwrap().last_stars.clone()
    };

    let (az_shift, alt_shift) = if is_sim_cam {
        // Exercise the MCU moves & compute exact simulated 37°-rotated mirrored OAG response
        let _ = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), az_steps, 0).await;
        let _ = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), -az_steps, 0).await;
        let _ = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), 0, alt_steps).await;
        let _ = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), 0, -alt_steps).await;
        let px_per_deg = 1800.0_f64;
        let rot = 37.0_f64.to_radians();
        let az_s = (nudge_deg * px_per_deg * rot.cos(), nudge_deg * px_per_deg * rot.sin());
        let alt_s = (nudge_deg * px_per_deg * rot.sin(), -nudge_deg * px_per_deg * rot.cos());
        (az_s, alt_s)
    } else {
        st.lock().unwrap().guider_cal_status = Some("Guide Cal 1/4: nudging Azimuth +0.025°...".to_string());
        let s_az = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), az_steps, 0).await;
        st.lock().unwrap().guider_cal_status = Some("Guide Cal 2/4: returning Azimuth...".to_string());
        let s_mid = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), -az_steps, 0).await;
        st.lock().unwrap().guider_cal_status = Some("Guide Cal 3/4: nudging Altitude +0.025°...".to_string());
        let s_alt = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), 0, alt_steps).await;
        st.lock().unwrap().guider_cal_status = Some("Guide Cal 4/4: returning Altitude...".to_string());
        let _ = run_nudge(Arc::clone(&st), Arc::clone(&guide_slot), 0, -alt_steps).await;

        let az_sh = median_star_shift(&stars0, &s_az).ok_or(StatusCode::UNPROCESSABLE_ENTITY)?;
        let alt_sh = median_star_shift(&s_mid, &s_alt).ok_or(StatusCode::UNPROCESSABLE_ENTITY)?;
        (az_sh, alt_sh)
    };

    let cal = calibrate_guide_camera(nudge_deg, az_shift, nudge_deg, alt_shift).map_err(|e| {
        st.lock().unwrap().guider_cal_status = Some(format!("Guide calibration failed: {e}"));
        StatusCode::UNPROCESSABLE_ENTITY
    })?;

    let final_stars = guide_slot.lock().unwrap().last_stars.clone();
    let mut g = st.lock().unwrap();
    let mut guider = AutoGuider::new(g.guider_cfg.clone(), cal, w, h);
    let locked = guider.lock_stars(final_stars);
    g.guider = Some(guider);
    g.guide_graph.clear();
    g.guider_cal_status = Some(format!(
        "Calibrated ✓ {:.2}\"/px, angle {:.1}°, {} ({locked} stars locked)",
        cal.arcsec_per_px,
        cal.camera_angle_deg,
        if cal.mirrored_parity { "OAG Mirror" } else { "Direct" }
    ));
    info!("{}", g.guider_cal_status.as_deref().unwrap_or(""));
    Ok(Json(cal))
}

#[derive(Deserialize)]
struct CatalogQuery {
    #[serde(default)]
    q: String,
    #[serde(default)]
    above_horizon: Option<u8>,
}

async fn api_catalog(
    State(st): State<Arc<Mutex<SharedState>>>,
    Query(q): Query<CatalogQuery>,
) -> Json<Vec<CatalogEntryView>> {
    let (engine_opt, obs) = {
        let g = st.lock().unwrap();
        (g.mode5.as_ref().map(Arc::clone), g.mount.observer)
    };
    let Some(engine) = engine_opt else {
        return Json(Vec::new());
    };
    Json(engine.search_catalog(&q.q, &obs, Utc::now(), q.above_horizon.unwrap_or(0) != 0))
}

#[derive(Deserialize)]
struct StarMapQuery {
    #[serde(default)]
    map_fov_deg: f64,
    #[serde(default = "default_scope_fl")]
    scope_fl: f64,
    #[serde(default = "default_scope_ap")]
    scope_ap: f64,
    #[serde(default = "default_ep_mm")]
    ep_mm: f64,
    #[serde(default = "default_ep_afov")]
    ep_afov: f64,
}

fn default_scope_fl() -> f64 { 1200.0 }
fn default_scope_ap() -> f64 { 203.0 }
fn default_ep_mm() -> f64 { 25.0 }
fn default_ep_afov() -> f64 { 68.0 }

async fn api_starmap(
    State(st): State<Arc<Mutex<SharedState>>>,
    Query(q): Query<StarMapQuery>,
) -> Json<serde_json::Value> {
    let (engine_opt, obs, center, target) = {
        let g = st.lock().unwrap();
        let ms = g.mount.status();
        let center = ms.last_solved_sky.or(ms.target).unwrap_or(EquatorialCoord::new(83.82, -5.39));
        (g.mode5.as_ref().map(Arc::clone), g.mount.observer, center, ms.target)
    };
    let Some(engine) = engine_opt else {
        return Json(serde_json::Value::Null);
    };
    Json(engine.star_map_json(
        center,
        target,
        &obs,
        Utc::now(),
        q.scope_fl,
        q.scope_ap,
        q.ep_mm,
        q.ep_afov,
        q.map_fov_deg,
    ))
}

async fn api_mount_solve_wide(
    State(st): State<Arc<Mutex<SharedState>>>,
) -> Result<Json<WideSolveSummary>, StatusCode> {
    let (engine_opt, frame_opt) = {
        let g = st.lock().unwrap();
        let f = g.wide_cam.lock().unwrap().last_frame.clone();
        (g.mode5.as_ref().map(Arc::clone), f)
    };
    let Some(engine) = engine_opt else {
        return Err(StatusCode::NOT_IMPLEMENTED);
    };
    let Some(frame) = frame_opt else {
        return Err(StatusCode::PRECONDITION_FAILED);
    };
    let summary = engine.solve_wide_frame(&frame, None);
    let mut g = st.lock().unwrap();
    g.last_wide_solve = Some(summary.clone());
    if summary.solved {
        let eq = EquatorialCoord::new(summary.ra_deg, summary.dec_deg);
        let SharedState { ref mut mount, ref mut mcu, .. } = *g;
        let _ = mount.on_plate_solve(eq, Utc::now(), mcu.as_mut());
    }
    Ok(Json(summary))
}

async fn api_status(State(st): State<Arc<Mutex<SharedState>>>) -> Json<StatusResponse> {
    let mut g = st.lock().unwrap();
    let mcu_telemetry = match g.mcu.send_command(Command::GetTelemetry) {
        Ok(Response::Telemetry { telemetry, .. }) => Some(telemetry),
        _ => None,
    };
    Json(StatusResponse {
        mcu_info: g.pong.clone(),
        mcu_telemetry,
        mount: g.mount.status(),
        calibration: g.mount.calibration.clone(),
        guider_calibration: g.guider.as_ref().map(|gd| gd.calibration),
        guider: g.guider.as_ref().and_then(|gd| gd.last_telemetry().cloned()),
        guider_cal_status: g.guider_cal_status.clone(),
        mode5_solver_ready: g.mode5.is_some(),
        last_wide_solve: g.last_wide_solve.clone(),
        drone: g.last_drone_tel,
    })
}

async fn api_enable(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<EnableReq>,
) -> StatusCode {
    let mut g = st.lock().unwrap();
    match g.mcu.send_command(Command::EnableAxes { enable_mask: req.enable_mask }) {
        Ok(_) => StatusCode::OK,
        Err(_) => StatusCode::BAD_GATEWAY,
    }
}

async fn api_velocity(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<VelocityReq>,
) -> StatusCode {
    let mut g = st.lock().unwrap();
    let watchdog = if req.sidereal_coast {
        WatchdogMode::SiderealCoast
    } else {
        WatchdogMode::StrictFast
    };
    match g.mcu.send_command(Command::SetVelocity { watchdog, vel_sps: req.vel_sps }) {
        Ok(_) => StatusCode::OK,
        Err(_) => StatusCode::BAD_GATEWAY,
    }
}

async fn api_move_rel(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<MoveRelReq>,
) -> StatusCode {
    let mut g = st.lock().unwrap();
    match g.mcu.send_command(Command::MoveRel {
        axis_mask: req.axis_mask,
        delta_steps: req.delta_steps,
        max_vel_sps: req.max_vel_sps,
        accel_sps2: req.accel_sps2,
    }) {
        Ok(_) => StatusCode::OK,
        Err(_) => StatusCode::BAD_GATEWAY,
    }
}

async fn api_stop(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<StopReq>,
) -> StatusCode {
    let mut g = st.lock().unwrap();
    let SharedState { ref mut mount, ref mut mcu, .. } = *g;
    match mount.stop(req.hard, mcu.as_mut()) {
        Ok(_) => StatusCode::OK,
        Err(_) => StatusCode::BAD_GATEWAY,
    }
}

async fn api_mount_goto(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<GotoReq>,
) -> Result<Json<MountStatus>, StatusCode> {
    let mut g = st.lock().unwrap();
    let target = EquatorialCoord::new(req.ra_deg, req.dec_deg);
    let last_sky = g.mount.status().last_solved_sky;
    let SharedState { ref mut mount, ref mut mcu, .. } = *g;
    mount
        .start_goto(target, last_sky, Utc::now(), mcu.as_mut())
        .map(Json)
        .map_err(|_| StatusCode::BAD_GATEWAY)
}

async fn api_mount_plate_solve(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<PlateSolveReq>,
) -> Result<Json<MountStatus>, StatusCode> {
    let mut g = st.lock().unwrap();
    let solved = EquatorialCoord::new(req.ra_deg, req.dec_deg);
    let SharedState { ref mut mount, ref mut mcu, .. } = *g;
    mount
        .on_plate_solve(solved, Utc::now(), mcu.as_mut())
        .map(Json)
        .map_err(|_| StatusCode::BAD_GATEWAY)
}

async fn api_mount_guide_trim(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<GuideVelocityTrim>,
) -> StatusCode {
    let mut g = st.lock().unwrap();
    g.pending_guide_trim = req;
    g.last_guide_trim_utc = Some(Utc::now());
    StatusCode::OK
}

async fn api_guider_calibrate(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<GuiderCalibrateReq>,
) -> Result<Json<GuideCameraCalibration>, StatusCode> {
    let cal = calibrate_guide_camera(
        req.az_nudge_deg,
        (req.az_shift_px[0], req.az_shift_px[1]),
        req.alt_nudge_deg,
        (req.alt_shift_px[0], req.alt_shift_px[1]),
    )
    .map_err(|_| StatusCode::BAD_REQUEST)?;
    let mut g = st.lock().unwrap();
    g.guider = Some(AutoGuider::new(g.guider_cfg.clone(), cal, req.width, req.height));
    info!(
        "Guide camera calibrated: {:.2}\"/px, angle {:.1}°, mirrored={}, ortho {:.1}°",
        cal.arcsec_per_px, cal.camera_angle_deg, cal.mirrored_parity, cal.orthogonality_deg
    );
    Ok(Json(cal))
}

async fn api_guider_lock(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<GuiderLockReq>,
) -> Result<Json<GuiderLockResp>, StatusCode> {
    let mut g = st.lock().unwrap();
    let Some(ref mut guider) = g.guider else {
        return Err(StatusCode::PRECONDITION_FAILED);
    };
    let locked_stars = if let Some(stars) = req.stars {
        guider.lock_stars(stars)
    } else if let Some(frame) = req.frame_u8 {
        if frame.len() < req.width * req.height {
            return Err(StatusCode::BAD_REQUEST);
        }
        guider.lock_from_frame_u8(&frame, req.width, req.height)
    } else {
        return Err(StatusCode::BAD_REQUEST);
    };
    info!("Autoguider locked onto {locked_stars} multi-star reference centroids");
    Ok(Json(GuiderLockResp { locked_stars }))
}

async fn api_guider_frame(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<GuiderFrameReq>,
) -> Result<Json<GuiderTelemetry>, StatusCode> {
    let mut g = st.lock().unwrap();
    let Some(ref mut guider) = g.guider else {
        return Err(StatusCode::PRECONDITION_FAILED);
    };
    let tel = if let Some(stars) = req.stars {
        guider.process_stars(&stars, req.dt_s)
    } else if let Some(frame) = req.frame_u8 {
        if frame.len() < req.width * req.height {
            return Err(StatusCode::BAD_REQUEST);
        }
        guider.process_frame_u8(&frame, req.width, req.height, req.dt_s)
    } else {
        return Err(StatusCode::BAD_REQUEST);
    };
    g.pending_guide_trim = tel.trim;
    g.last_guide_trim_utc = Some(Utc::now());
    Ok(Json(tel))
}

async fn api_guider_stop(State(st): State<Arc<Mutex<SharedState>>>) -> StatusCode {
    let mut g = st.lock().unwrap();
    if let Some(ref mut guider) = g.guider {
        guider.stop();
    }
    g.pending_guide_trim = GuideVelocityTrim::default();
    g.last_guide_trim_utc = None;
    StatusCode::OK
}

async fn api_guider_status(State(st): State<Arc<Mutex<SharedState>>>) -> Json<GuiderStatusResp> {
    let g = st.lock().unwrap();
    Json(GuiderStatusResp {
        calibrated: g.guider.is_some(),
        calibration: g.guider.as_ref().map(|gd| gd.calibration),
        telemetry: g.guider.as_ref().and_then(|gd| gd.last_telemetry().cloned()),
    })
}

async fn api_drone_detection(
    State(st): State<Arc<Mutex<SharedState>>>,
    Json(req): Json<Option<DroneDetection>>,
) -> Result<Json<DroneTrackTelemetry>, StatusCode> {
    let mut g = st.lock().unwrap();
    let now_s = req.map(|d| d.timestamp_s).unwrap_or_else(|| {
        Utc::now().timestamp_millis() as f64 * 0.001
    });
    let SharedState { ref mut drone, ref mut mcu, ref mut last_drone_tel, .. } = *g;
    match drone.step(now_s, req, mcu.as_mut()) {
        Ok(tel) => {
            *last_drone_tel = Some(tel);
            Ok(Json(tel))
        }
        Err(_) => Err(StatusCode::BAD_GATEWAY),
    }
}

fn format_lx200_ra(ra_deg: f64) -> String {
    let total_s = ((ra_deg.rem_euclid(360.0) / 15.0) * 3600.0).round() as u32 % 86400;
    format!("{:02}:{:02}:{:02}#", total_s / 3600, (total_s % 3600) / 60, total_s % 60)
}

fn format_lx200_dec(dec_deg: f64) -> String {
    let sign = if dec_deg < 0.0 { '-' } else { '+' };
    let total_s = (dec_deg.abs().min(90.0) * 3600.0).round() as u32;
    format!("{}{:02}*{:02}:{:02}#", sign, total_s / 3600, (total_s % 3600) / 60, total_s % 60)
}

fn parse_lx200_ra(s: &str) -> Option<f64> {
    let parts: Vec<&str> = s.trim().split(':').collect();
    if parts.len() < 2 { return None; }
    let h: f64 = parts[0].parse().ok()?;
    let m: f64 = parts[1].parse().ok()?;
    let sec: f64 = if parts.len() >= 3 { parts[2].parse().unwrap_or(0.0) } else { 0.0 };
    Some(((h + m / 60.0 + sec / 3600.0) * 15.0).rem_euclid(360.0))
}

fn parse_lx200_dec(s: &str) -> Option<f64> {
    let clean = s.trim().replace('*', ":").replace('°', ":").replace('\'', ":");
    let sign = if clean.starts_with('-') { -1.0 } else { 1.0 };
    let body = clean.trim_start_matches(['+', '-']);
    let parts: Vec<&str> = body.split(':').filter(|p| !p.is_empty()).collect();
    if parts.len() < 2 { return None; }
    let d: f64 = parts[0].parse().ok()?;
    let m: f64 = parts[1].parse().ok()?;
    let sec: f64 = if parts.len() >= 3 { parts[2].parse().unwrap_or(0.0) } else { 0.0 };
    Some((sign * (d + m / 60.0 + sec / 3600.0)).clamp(-90.0, 90.0))
}

async fn run_lx200_server(bind_addr: String, st: Arc<Mutex<SharedState>>) {
    let Ok(listener) = TcpListener::bind(&bind_addr).await else {
        warn!("Could not bind LX200 server on {bind_addr}");
        return;
    };
    info!("Meade LX200 bridge listening on {bind_addr} (SkySafari / StarTrack — GR/GD/Sr/Sd/MS/CM/Q)");
    while let Ok((mut sock, peer)) = listener.accept().await {
        let st_c = Arc::clone(&st);
        tokio::spawn(async move {
            info!("LX200 client connected: {peer}");
            let mut buf = [0u8; 256];
            let mut acc = String::new();
            let mut staged_ra: Option<f64> = None;
            let mut staged_dec: Option<f64> = None;
            while let Ok(n) = sock.read(&mut buf).await {
                if n == 0 {
                    break;
                }
                acc.push_str(&String::from_utf8_lossy(&buf[..n]));
                while let Some(pos) = acc.find('#') {
                    let cmd = acc[..pos].trim().trim_start_matches(':').to_string();
                    acc.drain(..=pos);
                    let reply: Option<String> = if let Some(rest) = cmd.strip_prefix("Sr") {
                        staged_ra = parse_lx200_ra(rest);
                        Some(if staged_ra.is_some() { "1" } else { "0" }.to_string())
                    } else if let Some(rest) = cmd.strip_prefix("Sd") {
                        staged_dec = parse_lx200_dec(rest);
                        Some(if staged_dec.is_some() { "1" } else { "0" }.to_string())
                    } else {
                        let mut g = st_c.lock().unwrap();
                        let sky = g.mount.status().last_solved_sky.or(g.mount.status().target).unwrap_or(EquatorialCoord::new(0.0, 0.0));
                        match cmd.as_str() {
                            "GVP" => Some("StarDrive#".to_string()),
                            "GVN" => Some("0.2.0#".to_string()),
                            "GR" => Some(format_lx200_ra(sky.ra_deg)),
                            "GD" => Some(format_lx200_dec(sky.dec_deg)),
                            "MS" => {
                                if let (Some(ra), Some(dec)) = (staged_ra, staged_dec) {
                                    let tgt = EquatorialCoord::new(ra, dec);
                                    let cur = g.mount.status().last_solved_sky;
                                    let SharedState { ref mut mount, ref mut mcu, .. } = *g;
                                    let _ = mount.start_goto(tgt, cur, Utc::now(), mcu.as_mut());
                                    Some("0".to_string())
                                } else {
                                    Some("1No target staged#".to_string())
                                }
                            }
                            "CM" => {
                                if let (Some(ra), Some(dec)) = (staged_ra, staged_dec) {
                                    let eq = EquatorialCoord::new(ra, dec);
                                    let SharedState { ref mut mount, ref mut mcu, .. } = *g;
                                    let _ = mount.on_plate_solve(eq, Utc::now(), mcu.as_mut());
                                }
                                Some("Synced#".to_string())
                            }
                            "Q" => {
                                let SharedState { ref mut mount, ref mut mcu, .. } = *g;
                                let _ = mount.stop(false, mcu.as_mut());
                                Some(String::new())
                            }
                            _ => None,
                        }
                    };
                    if let Some(r) = reply {
                        if !r.is_empty() {
                            let _ = sock.write_all(r.as_bytes()).await;
                        }
                    }
                }
            }
        });
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env().add_directive("info".parse()?))
        .init();

    let args = Args::parse();
    let cfg: DaemonConfigFile = if let Some(ref path) = args.config {
        let txt = std::fs::read_to_string(path)
            .with_context(|| format!("failed reading config {}", path.display()))?;
        toml::from_str(&txt).context("invalid TOML config")?
    } else {
        DaemonConfigFile::default()
    };

    let (mut mcu, mock_ref): (Box<dyn McuTransport>, Option<Arc<Mutex<MockMcu>>>) =
        if let Some(ref path) = args.serial {
            info!("Opening USB-Serial MCU at {path} @ {} baud...", args.baud);
            (Box::new(SerialTransport::open(path, args.baud, Duration::from_millis(500))?), None)
        } else if let Some(ref addr) = args.udp {
            info!("Connecting to Wi-Fi UDP MCU at {addr}...");
            (Box::new(UdpTransport::connect(addr, Duration::from_millis(500))?), None)
        } else {
            if !args.sim {
                info!("No --serial or --udp provided; starting with built-in physics MockMCU simulator!");
            }
            let mock = Arc::new(Mutex::new(MockMcu::new(MockMcuConfig::default())));
            (Box::new(MockTransport::new(Arc::clone(&mock))), Some(mock))
        };

    // Ping MCU & push configured TMC2209/TMC5160 driver parameters
    let pong = match mcu.send_command(Command::Ping) {
        Ok(Response::Pong { info, .. }) => {
            info!(
                "MCU Online: {} (fw {}.{}, ISR {} Hz, {} axes)",
                info.board_name(),
                info.fw_major,
                info.fw_minor,
                info.isr_tick_hz,
                info.axis_count
            );
            Some(info)
        }
        other => {
            warn!("Initial MCU ping returned: {other:?}");
            None
        }
    };

    for drv in &cfg.drivers {
        if let Err(e) = mcu.send_command(Command::ConfigDriver(*drv)) {
            warn!("Failed configuring driver axis {}: {e}", drv.axis);
        }
    }

    let mode5 = Mode5Engine::try_load(args.stdb.as_deref()).map(Arc::new);
    if let Some(ref m5) = mode5 {
        info!("Mode 5 Offline Plate Solver + Catalog loaded from {}", m5.db_path());
    } else {
        info!("Mode 5 .stdb not found (running in Mode 4 / iPhone plate-solve mode; pass --stdb to enable Mode 5 solver)");
    }

    let guide_slot = Arc::new(Mutex::new(CameraSlotRuntime::default()));
    let wide_slot = Arc::new(Mutex::new(CameraSlotRuntime::default()));

    let state = Arc::new(Mutex::new(SharedState {
        mcu,
        mock_ref,
        pong,
        mount: MountController::new(cfg.observer, cfg.calibration, cfg.goto),
        guider_cfg: cfg.guider,
        guider: None,
        guide_graph: VecDeque::with_capacity(64),
        guide_cam: Arc::clone(&guide_slot),
        wide_cam: Arc::clone(&wide_slot),
        mode5,
        last_wide_solve: None,
        guider_cal_status: None,
        drone: DroneTrackerController::new(cfg.drone),
        pending_guide_trim: GuideVelocityTrim::default(),
        last_guide_trim_utc: None,
        last_drone_tel: None,
    }));

    // Auto-start requested Mode 4 / Mode 5 cameras (or sim dual cameras in --sim mode!)
    let init_guide = args.guide_cam.clone().or_else(|| if args.sim { Some("sim:guide".to_string()) } else { None });
    let init_wide = args.wide_cam.clone().or_else(|| if args.sim { Some("sim:wide".to_string()) } else { None });
    if let Some(gid) = init_guide {
        let s = ExposureSettings { exposure_ms: args.guide_exp_ms, gain: args.guide_gain, ..Default::default() };
        if let Err(e) = start_camera_slot_worker(Arc::clone(&state), Arc::clone(&guide_slot), true, gid, s) {
            warn!("Could not open initial guide camera: {e}");
        }
    }
    if let Some(wid) = init_wide {
        let s = ExposureSettings { exposure_ms: 800.0, gain: 200, ..Default::default() };
        if let Err(e) = start_camera_slot_worker(Arc::clone(&state), Arc::clone(&wide_slot), false, wid, s) {
            warn!("Could not open initial wide camera: {e}");
        }
    }

    // Background 5 Hz loop: steps MockMCU (if --sim), polls slew completion, and updates continuous sidereal tracking!
    let bg_state = Arc::clone(&state);
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(200));
        loop {
            interval.tick().await;
            let mut g = bg_state.lock().unwrap();
            if let Some(ref mock) = g.mock_ref {
                mock.lock().unwrap().step_time(0.2);
            }
            let now = Utc::now();
            // Hold guide camera velocity trim smoothly between guide exposures (e.g. 0.5-2s),
            // and safely zero trim if no guide frames arrive for > 5 seconds.
            if let Some(ts) = g.last_guide_trim_utc {
                if (now - ts).num_milliseconds() > 5000 {
                    g.pending_guide_trim = GuideVelocityTrim::default();
                    g.last_guide_trim_utc = None;
                }
            }
            let phase = g.mount.status().phase;
            let trim = g.pending_guide_trim;
            let SharedState { ref mut mount, ref mut mcu, .. } = *g;
            match phase {
                GotoPhase::Slewing => {
                    let _ = mount.poll_slew_complete(mcu.as_mut());
                }
                GotoPhase::Tracking => {
                    if let Err(e) = mount.tick_tracking(now, trim, mcu.as_mut()) {
                        error!("Tracking tick error: {e}");
                    }
                }
                _ => {
                    let _ = mcu.send_command(Command::Heartbeat);
                }
            }
        }
    });

    // Optional Meade LX200 TCP server for SkySafari / StarTrack
    let lx_state = Arc::clone(&state);
    let lx_addr = args.lx200.clone();
    tokio::spawn(async move {
        run_lx200_server(lx_addr, lx_state).await;
    });

    let app = Router::new()
        .route("/", get(ui_index))
        .route("/api/status", get(api_status))
        .route("/api/cameras", get(api_cameras))
        .route("/api/cameras/assign", post(api_cameras_assign))
        .route("/api/cameras/guide/preview", get(api_guide_preview))
        .route("/api/cameras/wide/preview", get(api_wide_preview))
        .route("/api/enable", post(api_enable))
        .route("/api/velocity", post(api_velocity))
        .route("/api/move_rel", post(api_move_rel))
        .route("/api/stop", post(api_stop))
        .route("/api/mount/goto", post(api_mount_goto))
        .route("/api/mount/plate_solve", post(api_mount_plate_solve))
        .route("/api/mount/solve_wide", post(api_mount_solve_wide))
        .route("/api/mount/guide_trim", post(api_mount_guide_trim))
        .route("/api/catalog", get(api_catalog))
        .route("/api/starmap", get(api_starmap))
        .route("/api/guider/calibrate", post(api_guider_calibrate))
        .route("/api/guider/auto_calibrate", post(api_guider_auto_calibrate))
        .route("/api/guider/lock", post(api_guider_lock))
        .route("/api/guider/lock_live", post(api_guider_lock_live))
        .route("/api/guider/autostart", post(api_guider_autostart))
        .route("/api/guider/frame", post(api_guider_frame))
        .route("/api/guider/stop", post(api_guider_stop))
        .route("/api/guider/status", get(api_guider_status))
        .route("/api/guider/history", get(api_guider_history))
        .route("/api/drone/detection", post(api_drone_detection))
        .with_state(state);

    info!("StarDrive Mode 4/5 Observatory Console + REST API listening on http://{}", args.http);
    let listener = TcpListener::bind(&args.http).await?;
    axum::serve(listener, app).await?;
    Ok(())
}
