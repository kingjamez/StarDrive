//! Runtime `dlopen` driver for ZWO ASI USB2/USB3 Astronomy Cameras (`libASICamera2.so` / `.dylib`).
//!
//! Directly supports **ASI120MM**, **ASI220MM**, **ASI174MM**, and any other ZWO ASI camera
//! with zero compile-time SDK dependency!

use crate::dynlib::DynLib;
use crate::{AstroCamera, CameraDescriptor, CameraKind, ExposureSettings, GrayFrame};
use anyhow::{anyhow, bail, Result};
use chrono::Utc;
use std::ffi::c_int;
use std::thread;
use std::time::{Duration, Instant};

// ZWO ASICamera2 C API constants
const ASI_IMG_RAW8: c_int = 0;
const ASI_GAIN: c_int = 0;
const ASI_EXPOSURE: c_int = 1; // microseconds
const ASI_EXP_WORKING: c_int = 1;
const ASI_EXP_SUCCESS: c_int = 2;

/// Matches `struct _ASI_CAMERA_INFO` from ZWO `ASICamera2.h`.
#[repr(C)]
#[derive(Clone)]
struct AsiCameraInfo {
    name: [u8; 64],
    camera_id: c_int,
    max_height: i64,
    max_width: i64,
    is_color_cam: c_int,
    bayer_pattern: c_int,
    supported_bins: [c_int; 16],
    supported_video_format: [c_int; 8],
    pixel_size: f64,
    mechanical_shutter: c_int,
    st4_port: c_int,
    is_cooler_cam: c_int,
    is_usb3_host: c_int,
    is_usb3_camera: c_int,
    elec_per_adu: f32,
    bit_depth: c_int,
    is_trigger_cam: c_int,
    unused: [u8; 16],
}

impl Default for AsiCameraInfo {
    fn default() -> Self {
        unsafe { std::mem::zeroed() }
    }
}

type FnGetNum = unsafe extern "C" fn() -> c_int;
type FnGetProp = unsafe extern "C" fn(*mut AsiCameraInfo, c_int) -> c_int;
type FnOpen = unsafe extern "C" fn(c_int) -> c_int;
type FnInit = unsafe extern "C" fn(c_int) -> c_int;
type FnClose = unsafe extern "C" fn(c_int) -> c_int;
type FnSetRoi = unsafe extern "C" fn(c_int, c_int, c_int, c_int, c_int) -> c_int;
type FnSetCtrl = unsafe extern "C" fn(c_int, c_int, i64, c_int) -> c_int;
type FnStartExp = unsafe extern "C" fn(c_int, c_int) -> c_int;
type FnGetExpStatus = unsafe extern "C" fn(c_int, *mut c_int) -> c_int;
type FnGetData = unsafe extern "C" fn(c_int, *mut u8, i64) -> c_int;

const LIB_CANDIDATES: &[&str] = &[
    "/usr/local/lib/libASICamera2.so",
    "/usr/lib/libASICamera2.so",
    "/usr/lib/aarch64-linux-gnu/libASICamera2.so",
    "libASICamera2.so",
    "/usr/local/lib/libASICamera2.dylib",
    "libASICamera2.dylib",
];

fn cstr_name(raw: &[u8]) -> String {
    let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    String::from_utf8_lossy(&raw[..end]).trim().to_string()
}

/// Enumerate all connected ZWO ASI cameras (ASI120MM, ASI220MM, ASI174MM, etc.).
/// Returns an empty list cleanly if `libASICamera2` is not installed.
pub fn discover_zwo_cameras() -> Vec<CameraDescriptor> {
    let Some(lib) = DynLib::open_first(LIB_CANDIDATES) else {
        return Vec::new();
    };
    let (Some(get_num), Some(get_prop)) = (unsafe {
        (
            lib.symbol::<FnGetNum>("ASIGetNumOfConnectedCameras"),
            lib.symbol::<FnGetProp>("ASIGetCameraProperty"),
        )
    }) else {
        return Vec::new();
    };

    let n = unsafe { get_num() };
    let mut out = Vec::new();
    for idx in 0..n.max(0) {
        let mut info = AsiCameraInfo::default();
        if unsafe { get_prop(&mut info, idx) } == 0 {
            let name = cstr_name(&info.name);
            out.push(CameraDescriptor {
                id: format!("zwo:{}", info.camera_id),
                name: if name.is_empty() {
                    format!("ZWO ASI #{}", info.camera_id)
                } else {
                    name
                },
                kind: CameraKind::ZwoAsi,
                sensor_hint: format!(
                    "{}x{} {:.2}um {}",
                    info.max_width,
                    info.max_height,
                    info.pixel_size,
                    if info.is_color_cam == 0 { "Mono" } else { "Color" }
                ),
                max_width: info.max_width.max(1) as u32,
                max_height: info.max_height.max(1) as u32,
                pixel_size_um: info.pixel_size,
                is_mono: info.is_color_cam == 0,
                available: true,
            });
        }
    }
    out
}

pub struct ZwoAsiCamera {
    _lib: DynLib,
    camera_id: c_int,
    desc: CameraDescriptor,
    settings: ExposureSettings,
    width: u32,
    height: u32,
    fn_close: FnClose,
    fn_set_roi: FnSetRoi,
    fn_set_ctrl: FnSetCtrl,
    fn_start_exp: FnStartExp,
    fn_get_status: FnGetExpStatus,
    fn_get_data: FnGetData,
}

impl ZwoAsiCamera {
    pub fn open(camera_id: c_int, settings: ExposureSettings) -> Result<Self> {
        let lib = DynLib::open_first(LIB_CANDIDATES)
            .ok_or_else(|| anyhow!("libASICamera2.so not installed (place ZWO Linux ARM64 SDK in /usr/local/lib/)"))?;

        let (get_num, get_prop, fn_open, fn_init, fn_close, fn_set_roi, fn_set_ctrl, fn_start_exp, fn_get_status, fn_get_data) = unsafe {
            (
                lib.symbol::<FnGetNum>("ASIGetNumOfConnectedCameras").ok_or_else(|| anyhow!("missing ASIGetNumOfConnectedCameras"))?,
                lib.symbol::<FnGetProp>("ASIGetCameraProperty").ok_or_else(|| anyhow!("missing ASIGetCameraProperty"))?,
                lib.symbol::<FnOpen>("ASIOpenCamera").ok_or_else(|| anyhow!("missing ASIOpenCamera"))?,
                lib.symbol::<FnInit>("ASIInitCamera").ok_or_else(|| anyhow!("missing ASIInitCamera"))?,
                lib.symbol::<FnClose>("ASICloseCamera").ok_or_else(|| anyhow!("missing ASICloseCamera"))?,
                lib.symbol::<FnSetRoi>("ASISetROIFormat").ok_or_else(|| anyhow!("missing ASISetROIFormat"))?,
                lib.symbol::<FnSetCtrl>("ASISetControlValue").ok_or_else(|| anyhow!("missing ASISetControlValue"))?,
                lib.symbol::<FnStartExp>("ASIStartExposure").ok_or_else(|| anyhow!("missing ASIStartExposure"))?,
                lib.symbol::<FnGetExpStatus>("ASIGetExpStatus").ok_or_else(|| anyhow!("missing ASIGetExpStatus"))?,
                lib.symbol::<FnGetData>("ASIGetDataAfterExp").ok_or_else(|| anyhow!("missing ASIGetDataAfterExp"))?,
            )
        };

        let n = unsafe { get_num() };
        let mut found: Option<AsiCameraInfo> = None;
        for i in 0..n.max(0) {
            let mut info = AsiCameraInfo::default();
            if unsafe { get_prop(&mut info, i) } == 0 && info.camera_id == camera_id {
                found = Some(info);
                break;
            }
        }
        let info = found.ok_or_else(|| anyhow!("ZWO ASI camera_id {camera_id} not connected"))?;
        if unsafe { fn_open(camera_id) } != 0 {
            bail!("ASIOpenCamera({camera_id}) failed (check USB permissions / zwo udev rules)");
        }
        if unsafe { fn_init(camera_id) } != 0 {
            unsafe { fn_close(camera_id); }
            bail!("ASIInitCamera({camera_id}) failed");
        }

        let desc = CameraDescriptor {
            id: format!("zwo:{camera_id}"),
            name: cstr_name(&info.name),
            kind: CameraKind::ZwoAsi,
            sensor_hint: format!("{}x{} {:.2}um", info.max_width, info.max_height, info.pixel_size),
            max_width: info.max_width.max(1) as u32,
            max_height: info.max_height.max(1) as u32,
            pixel_size_um: info.pixel_size,
            is_mono: info.is_color_cam == 0,
            available: true,
        };

        let mut cam = Self {
            _lib: lib,
            camera_id,
            desc,
            settings: settings.clone(),
            width: info.max_width.max(1) as u32,
            height: info.max_height.max(1) as u32,
            fn_close,
            fn_set_roi,
            fn_set_ctrl,
            fn_start_exp,
            fn_get_status,
            fn_get_data,
        };
        cam.configure(settings)?;
        Ok(cam)
    }
}

impl Drop for ZwoAsiCamera {
    fn drop(&mut self) {
        unsafe {
            (self.fn_close)(self.camera_id);
        }
    }
}

impl AstroCamera for ZwoAsiCamera {
    fn descriptor(&self) -> &CameraDescriptor {
        &self.desc
    }

    fn configure(&mut self, settings: ExposureSettings) -> Result<()> {
        let bin = settings.bin.clamp(1, 2) as u32;
        let max_w = (self.desc.max_width / bin) & !7; // ASI width must be multiple of 8
        let max_h = (self.desc.max_height / bin) & !1; // ASI height must be multiple of 2
        let w = if settings.width > 0 { (settings.width.min(max_w)) & !7 } else { max_w }.max(64);
        let h = if settings.height > 0 { (settings.height.min(max_h)) & !1 } else { max_h }.max(64);

        if unsafe { (self.fn_set_roi)(self.camera_id, w as c_int, h as c_int, bin as c_int, ASI_IMG_RAW8) } != 0 {
            bail!("ASISetROIFormat({w}x{h} bin={bin}) failed");
        }
        let exp_us = (settings.exposure_ms.clamp(0.1, 30_000.0) * 1000.0).round() as i64;
        unsafe {
            (self.fn_set_ctrl)(self.camera_id, ASI_EXPOSURE, exp_us, 0);
            (self.fn_set_ctrl)(self.camera_id, ASI_GAIN, settings.gain.clamp(0, 600) as i64, 0);
        }
        self.width = w;
        self.height = h;
        self.settings = settings;
        Ok(())
    }

    fn capture_gray8(&mut self) -> Result<GrayFrame> {
        if unsafe { (self.fn_start_exp)(self.camera_id, 0) } != 0 {
            bail!("ASIStartExposure failed");
        }
        let deadline = Instant::now() + Duration::from_secs_f64((self.settings.exposure_ms * 0.001) + 4.0);
        let mut status: c_int = ASI_EXP_WORKING;
        while Instant::now() < deadline {
            unsafe { (self.fn_get_status)(self.camera_id, &mut status); }
            if status != ASI_EXP_WORKING {
                break;
            }
            thread::sleep(Duration::from_millis(8));
        }
        if status != ASI_EXP_SUCCESS {
            bail!("ZWO ASI exposure failed (status={status})");
        }
        let nbytes = (self.width as usize) * (self.height as usize);
        let mut data = vec![0u8; nbytes];
        if unsafe { (self.fn_get_data)(self.camera_id, data.as_mut_ptr(), nbytes as i64) } != 0 {
            bail!("ASIGetDataAfterExp failed");
        }
        Ok(GrayFrame {
            width: self.width as usize,
            height: self.height as usize,
            exposure_s: self.settings.exposure_ms * 0.001,
            gain: self.settings.gain,
            timestamp_utc: Utc::now(),
            data,
        })
    }
}
