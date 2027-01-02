//! Tiny zero-dependency POSIX `dlopen`/`dlsym`/`dlclose` loader for runtime loading of
//! ZWO `libASICamera2.so` and SVBONY `libSVBCameraSDK.so` without requiring proprietary SDKs
//! at compile time.

use std::ffi::{c_char, c_int, c_void, CString};

const RTLD_NOW: c_int = 2;

extern "C" {
    fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    fn dlclose(handle: *mut c_void) -> c_int;
}

pub struct DynLib {
    handle: *mut c_void,
}

unsafe impl Send for DynLib {}
unsafe impl Sync for DynLib {}

impl DynLib {
    pub fn open_first(candidates: &[&str]) -> Option<Self> {
        for &path in candidates {
            if let Ok(cstr) = CString::new(path) {
                let h = unsafe { dlopen(cstr.as_ptr(), RTLD_NOW) };
                if !h.is_null() {
                    return Some(Self { handle: h });
                }
            }
        }
        None
    }

    /// Look up a C symbol by name and cast to function pointer `T`.
    pub unsafe fn symbol<T: Copy>(&self, name: &str) -> Option<T> {
        let cstr = CString::new(name).ok()?;
        let ptr = dlsym(self.handle, cstr.as_ptr());
        if ptr.is_null() {
            return None;
        }
        Some(std::mem::transmute_copy(&ptr))
    }
}

impl Drop for DynLib {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe {
                dlclose(self.handle);
            }
        }
    }
}
