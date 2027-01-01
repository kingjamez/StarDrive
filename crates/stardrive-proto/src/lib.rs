//! StarDrive Wire Protocol (`stardrive-proto`)
//!
//! Klipper-inspired deterministic binary framing shared identically across:
//! - Portable C++ MCU firmware (`firmware/src/protocol.h`) on BTT E3 RRF (STM32F407), FYSETC E4 (ESP32), etc.
//! - Any-Linux host daemon (`stardrive-daemon` on Raspberry Pi 3/4/5, BTT Pi v1.2.1, x86)
//! - iOS StarTrack app (Pi-free travel mode over Wi-Fi UDP to ESP32)
//! - Built-in physics-accurate `MockMcu` simulator for zero-hardware testing.

pub mod cobs;
pub mod mock_mcu;
pub mod packet;
pub mod transport;

pub use mock_mcu::{MockMcu, MockMcuConfig};
pub use packet::{
    AxisLimits, Command, DriverConfig, MotionState, PongInfo, Response, Telemetry, WatchdogMode,
    MAX_AXES, PROTOCOL_VERSION, Q16_ONE,
};
pub use transport::{McuTransport, UdpTransport};

#[cfg(feature = "serial")]
pub use transport::SerialTransport;
