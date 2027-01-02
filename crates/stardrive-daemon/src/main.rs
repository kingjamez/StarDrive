//! StarDrive Headless Any-Linux Daemon (`stardrive-daemon`)
//!
//! Runs identically on Raspberry Pi 3/4/5, BigTreeTech Pi v1.2.1 (Allwinner H616 ARM64),
//! x86 Linux mini-PCs, or macOS.
//!
//! Connects to any StarDrive MCU board (BTT E3 RRF v1.1 via USB-Serial, FYSETC E4 via USB/UDP,
//! or built-in `--sim` MockMCU), runs continuous background sidereal tracking & watchdog heartbeats,
//! and serves a clean REST JSON API (:8080) + Meade LX200 TCP bridge (:4030) for SkySafari/StarTrack!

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

async fn run_lx200_server(bind_addr: String, st: Arc<Mutex<SharedState>>) {
    let Ok(listener) = TcpListener::bind(&bind_addr).await else {
        warn!("Could not bind LX200 server on {bind_addr}");
        return;
    };
    info!("Meade LX200 bridge listening on {bind_addr} (SkySafari / StarTrack)");
    while let Ok((mut sock, peer)) = listener.accept().await {
        let st_c = Arc::clone(&st);
        tokio::spawn(async move {
            info!("LX200 client connected: {peer}");
            let mut buf = [0u8; 256];
            let mut acc = String::new();
            while let Ok(n) = sock.read(&mut buf).await {
                if n == 0 {
                    break;
                }
                acc.push_str(&String::from_utf8_lossy(&buf[..n]));
                while let Some(pos) = acc.find('#') {
                    let cmd = acc[..pos].trim().trim_start_matches(':').to_string();
                    acc.drain(..=pos);
                    let reply = {
                        let g = st_c.lock().unwrap();
                        let sky = g.mount.status().last_solved_sky.unwrap_or(EquatorialCoord::new(0.0, 0.0));
                        match cmd.as_str() {
                            "GVP" => Some("StarDrive#".to_string()),
                            "GVN" => Some("0.1.0#".to_string()),
                            "GR" => Some(format_lx200_ra(sky.ra_deg)),
                            "GD" => Some(format_lx200_dec(sky.dec_deg)),
                            "Q" => Some(String::new()),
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
        .route("/api/mount/guide_trim", post(api_mount_guide_trim))
        .route("/api/guider/calibrate", post(api_guider_calibrate))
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
