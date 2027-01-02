//! Runtime `dlopen` driver for SVBONY USB Astronomy Cameras (`libSVBCameraSDK.so` / `.dylib`).
//!
//! Supports SV305, SV405, SV705, SV905C/M guide & planetary cameras with zero compile-time SDK dependency.

use crate::dynlib::DynLib;
use crate::{AstroCamera, CameraDescriptor, CameraKind, ExposureSettings, GrayFrame};
use anyhow::{anyhow, bail, Result};
use chrono::Utc;
use std::ffi::c_int;

const SVB_IMG_RAW8: c_int = 0;
const SVB_GAIN: c_int = 0;
const SVB_EXPOSURE: c_int = 1; // microseconds

#[repr(C)]
#[derive(Clone)]
struct SvbCameraInfo {
    friendly_name: [u8; 32],
    port_type: [u8; 32],
    sn: [u8; 64],
    camera_id: c_int,
}

impl Default for SvbCameraInfo {
    fn default() -> Self {
        unsafe { std::mem::zeroed() }
    }
}

#[repr(C)]
#[derive(Clone)]
struct SvbCameraProperty {
    max_height: i64,
    max_width: i64,
    is_color_cam: c_int,
    bayer_pattern: c_int,
    supported_bins: [c_int; 16],
    supported_video_format: [c_int; 8],
    max_bit_depth: c_int,
    is_trigger_cam: c_int,
}

impl Default for SvbCameraProperty {
    fn default() -> Self {
        unsafe { std::mem::zeroed() }
    }
}

type FnGetNum = unsafe extern "C" fn() -> c_int;
type FnGetInfo = unsafe extern "C" fn(*mut SvbCameraInfo, c_int) -> c_int;
type FnOpen = unsafe extern "C" fn(c_int) -> c_int;
type FnClose = unsafe extern "C" fn(c_int) -> c_int;
type FnGetProp = unsafe extern "C" fn(c_int, *mut SvbCameraProperty) -> c_int;
type FnSetRoi = unsafe extern "C" fn(c_int, c_int, c_int, c_int, c_int, c_int) -> c_int;
type FnSetOutput = unsafe extern "C" fn(c_int, c_int) -> c_int;
type FnSetCtrl = unsafe extern "C" fn(c_int, c_int, i64, c_int) -> c_int;
type FnStartVid = unsafe extern "C" fn(c_int) -> c_int;
type FnStopVid = unsafe extern "C" fn(c_int) -> c_int;
type FnGetVid = unsafe extern "C" fn(c_int, *mut u8, i64, c_int) -> c_int;

const LIB_CANDIDATES: &[&str] = &[
    "/usr/local/lib/libSVBCameraSDK.so",
    "/usr/lib/libSVBCameraSDK.so",
    "/usr/lib/aarch64-linux-gnu/libSVBCameraSDK.so",
    "libSVBCameraSDK.so",
    "/usr/local/lib/libSVBCameraSDK.dylib",
    "libSVBCameraSDK.dylib",
];

fn cstr_name(raw: &[u8]) -> String {
    let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    String::from_utf8_lossy(&raw[..end]).trim().to_string()
}

pub fn discover_svbony_cameras() -> Vec<CameraDescriptor> {
    let Some(lib) = DynLib::open_first(LIB_CANDIDATES) else {
        return Vec::new();
    };
    let (Some(get_num), Some(get_info)) = (unsafe {
        (
            lib.symbol::<FnGetNum>("SVBGetNumOfConnectedCameras"),
            lib.symbol::<FnGetInfo>("SVBGetCameraInfo"),
        )
    }) else {
        return Vec::new();
    };

    let n = unsafe { get_num() };
    let mut out = Vec::new();
    for idx in 0..n.max(0) {
        let mut info = SvbCameraInfo::default();
        if unsafe { get_info(&mut info, idx) } == 0 {
            let name = cstr_name(&info.friendly_name);
            out.push(CameraDescriptor {
                id: format!("svbony:{}", info.camera_id),
                name: if name.is_empty() {
                    format!("SVBONY #{}", info.camera_id)
                } else {
                    name
                },
                kind: CameraKind::Svbony,
                sensor_hint: "SVBONY USB Astro".to_string(),
                max_width: 1280,
                max_height: 960,
                pixel_size_um: 3.75,
                is_mono: true,
                available: true,
            });
        }
    }
    out
}

pub struct SvbonyCamera {
    _lib: DynLib,
    camera_id: c_int,
    desc: CameraDescriptor,
    settings: ExposureSettings,
    width: u32,
    height: u32,
    fn_close: FnClose,
    fn_set_roi: FnSetRoi,
    fn_set_output: FnSetOutput,
    fn_set_ctrl: FnSetCtrl,
    fn_start_vid: FnStartVid,
    fn_stop_vid: FnStopVid,
    fn_get_vid: FnGetVid,
}

impl SvbonyCamera {
    pub fn open(camera_id: c_int, settings: ExposureSettings) -> Result<Self> {
        let lib = DynLib::open_first(LIB_CANDIDATES)
            .ok_or_else(|| anyhow!("libSVBCameraSDK.so not installed (place SVBONY Linux ARM64 SDK in /usr/local/lib/)"))?;

        let (fn_open, fn_close, fn_get_prop, fn_set_roi, fn_set_output, fn_set_ctrl, fn_start_vid, fn_stop_vid, fn_get_vid) = unsafe {
            (
                lib.symbol::<FnOpen>("SVBOpenCamera").ok_or_else(|| anyhow!("missing SVBOpenCamera"))?,
                lib.symbol::<FnClose>("SVBCloseCamera").ok_or_else(|| anyhow!("missing SVBCloseCamera"))?,
                lib.symbol::<FnGetProp>("SVBGetCameraProperty").ok_or_else(|| anyhow!("missing SVBGetCameraProperty"))?,
                lib.symbol::<FnSetRoi>("SVBSetROIFormat").ok_or_else(|| anyhow!("missing SVBSetROIFormat"))?,
                lib.symbol::<FnSetOutput>("SVBSetOutputImageType").ok_or_else(|| anyhow!("missing SVBSetOutputImageType"))?,
                lib.symbol::<FnSetCtrl>("SVBSetControlValue").ok_or_else(|| anyhow!("missing SVBSetControlValue"))?,
                lib.symbol::<FnStartVid>("SVBStartVideoCapture").ok_or_else(|| anyhow!("missing SVBStartVideoCapture"))?,
                lib.symbol::<FnStopVid>("SVBStopVideoCapture").ok_or_else(|| anyhow!("missing SVBStopVideoCapture"))?,
                lib.symbol::<FnGetVid>("SVBGetVideoData").ok_or_else(|| anyhow!("missing SVBGetVideoData"))?,
            )
        };

        if unsafe { fn_open(camera_id) } != 0 {
            bail!("SVBOpenCamera({camera_id}) failed");
        }
        let mut prop = SvbCameraProperty::default();
        let _ = unsafe { fn_get_prop(camera_id, &mut prop) };
        let max_w = if prop.max_width > 0 { prop.max_width as u32 } else { 1280 };
        let max_h = if prop.max_height > 0 { prop.max_height as u32 } else { 960 };

        let desc = CameraDescriptor {
            id: format!("svbony:{camera_id}"),
            name: format!("SVBONY #{camera_id}"),
            kind: CameraKind::Svbony,
            sensor_hint: format!("{max_w}x{max_h}"),
            max_width: max_w,
            max_height: max_h,
            pixel_size_um: 3.75,
            is_mono: prop.is_color_cam == 0,
            available: true,
        };

        let mut cam = Self {
            _lib: lib,
            camera_id,
            desc,
            settings: settings.clone(),
            width: max_w,
            height: max_h,
            fn_close,
            fn_set_roi,
            fn_set_output,
            fn_set_ctrl,
            fn_start_vid,
            fn_stop_vid,
            fn_get_vid,
        };
        cam.configure(settings)?;
        let _ = unsafe { (cam.fn_start_vid)(cam.camera_id) };
        Ok(cam)
    }
}

impl Drop for SvbonyCamera {
    fn drop(&mut self) {
        unsafe {
            (self.fn_stop_vid)(self.camera_id);
            (self.fn_close)(self.camera_id);
        }
    }
}

impl AstroCamera for SvbonyCamera {
    fn descriptor(&self) -> &CameraDescriptor {
        &self.desc
    }

    fn configure(&mut self, settings: ExposureSettings) -> Result<()> {
        let bin = settings.bin.clamp(1, 2) as u32;
        let max_w = (self.desc.max_width / bin) & !7;
        let max_h = (self.desc.max_height / bin) & !1;
        let w = if settings.width > 0 { settings.width.min(max_w) & !7 } else { max_w }.max(64);
        let h = if settings.height > 0 { settings.height.min(max_h) & !1 } else { max_h }.max(64);
        unsafe {
            let _ = (self.fn_stop_vid)(self.camera_id);
            (self.fn_set_output)(self.camera_id, SVB_IMG_RAW8);
            if (self.fn_set_roi)(self.camera_id, 0, 0, w as c_int, h as c_int, bin as c_int) != 0 {
                bail!("SVBSetROIFormat({w}x{h} bin={bin}) failed");
            }
            let exp_us = (settings.exposure_ms.clamp(0.1, 30_000.0) * 1000.0).round() as i64;
            (self.fn_set_ctrl)(self.camera_id, SVB_EXPOSURE, exp_us, 0);
            (self.fn_set_ctrl)(self.camera_id, SVB_GAIN, settings.gain.clamp(0, 600) as i64, 0);
            let _ = (self.fn_start_vid)(self.camera_id);
        }
        self.width = w;
        self.height = h;
        self.settings = settings;
        Ok(())
    }

    fn capture_gray8(&mut self) -> Result<GrayFrame> {
        let nbytes = (self.width as usize) * (self.height as usize);
        let mut data = vec![0u8; nbytes];
        let timeout_ms = (self.settings.exposure_ms as c_int) + 2500;
        if unsafe { (self.fn_get_vid)(self.camera_id, data.as_mut_ptr(), nbytes as i64, timeout_ms) } != 0 {
            bail!("SVBGetVideoData timed out or failed");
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
