//! Transport abstraction supporting USB-Serial (any Linux SBC / macOS), Wi-Fi UDP (ESP32 Pi-free mode),
//! and in-process `MockMcu` (automated tests & offline bench simulation).

use crate::cobs::{deframe_packet, frame_packet};
use crate::mock_mcu::MockMcu;
use crate::packet::{Command, Response};
use anyhow::{anyhow, bail, Context, Result};
use std::io::{Read, Write};
use std::net::UdpSocket;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub trait McuTransport: Send {
    fn send_command(&mut self, cmd: Command) -> Result<Response>;
}

/// Wrapper implementing `McuTransport` directly against an in-memory `MockMcu`.
pub struct MockTransport {
    pub mcu: Arc<Mutex<MockMcu>>,
    seq: u8,
}

impl MockTransport {
    pub fn new(mcu: Arc<Mutex<MockMcu>>) -> Self {
        Self { mcu, seq: 0 }
    }
}

impl McuTransport for MockTransport {
    fn send_command(&mut self, cmd: Command) -> Result<Response> {
        self.seq = self.seq.wrapping_add(1);
        let framed = frame_packet(&cmd.encode_payload(self.seq));
        let rsp_frame = self
            .mcu
            .lock()
            .map_err(|_| anyhow!("mock mcu poisoned"))?
            .handle_wire_frame(&framed)?;
        let payload = deframe_packet(&rsp_frame)?;
        Response::decode_payload(&payload)
    }
}

/// UDP transport for Pi-free iPhone/Laptop <-> ESP32 (FYSETC E4 / MKS TinyBee) Wi-Fi control.
pub struct UdpTransport {
    socket: UdpSocket,
    seq: u8,
}

impl UdpTransport {
    pub fn connect(remote_addr: &str, timeout: Duration) -> Result<Self> {
        let socket = UdpSocket::bind("0.0.0.0:0").context("failed to bind local UDP socket")?;
        socket
            .connect(remote_addr)
            .with_context(|| format!("failed to connect UDP to {remote_addr}"))?;
        socket.set_read_timeout(Some(timeout))?;
        socket.set_write_timeout(Some(timeout))?;
        Ok(Self { socket, seq: 0 })
    }
}

impl McuTransport for UdpTransport {
    fn send_command(&mut self, cmd: Command) -> Result<Response> {
        self.seq = self.seq.wrapping_add(1);
        let framed = frame_packet(&cmd.encode_payload(self.seq));
        self.socket.send(&framed)?;
        let mut rx = [0u8; 256];
        let n = self.socket.recv(&mut rx).context("UDP timeout waiting for MCU")?;
        let payload = deframe_packet(&rx[..n])?;
        Response::decode_payload(&payload)
    }
}

/// USB-Serial / UART transport for Raspberry Pi, BTT Pi v1.2.1, Linux, and macOS <-> BTT E3 RRF / ESP32 / SKR.
#[cfg(feature = "serial")]
pub struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
    timeout: Duration,
    seq: u8,
}

#[cfg(feature = "serial")]
impl SerialTransport {
    pub fn open(path: &str, baud: u32, timeout: Duration) -> Result<Self> {
        let port = serialport::new(path, baud)
            .timeout(timeout)
            .open()
            .with_context(|| format!("failed to open serial port {path} @ {baud}"))?;
        let _ = port.clear(serialport::ClearBuffer::Input);
        Ok(Self {
            port,
            timeout,
            seq: 0,
        })
    }
}

#[cfg(feature = "serial")]
impl McuTransport for SerialTransport {
    fn send_command(&mut self, cmd: Command) -> Result<Response> {
        self.seq = self.seq.wrapping_add(1);
        let framed = frame_packet(&cmd.encode_payload(self.seq));

        // Drain any stale RX bytes (e.g. ESP32 ROM boot banner) and prepend a 0x00
        // delimiter so the MCU resets any partial RX garbage cleanly.
        let _ = self.port.clear(serialport::ClearBuffer::Input);
        self.port.write_all(&[0x00])?;
        self.port.write_all(&framed)?;
        self.port.flush()?;

        // Read until we decode a valid COBS response frame or hit the overall timeout.
        let deadline = Instant::now() + self.timeout;
        let mut frame_buf = Vec::with_capacity(96);
        let mut byte = [0u8; 1];
        loop {
            if Instant::now() >= deadline {
                bail!("serial timeout waiting for valid COBS response from MCU");
            }
            match self.port.read(&mut byte) {
                Ok(1) => {
                    if byte[0] == 0x00 {
                        if frame_buf.is_empty() {
                            continue; // skip leading idle 0x00
                        }
                        frame_buf.push(0x00);
                        match deframe_packet(&frame_buf).and_then(|p| Response::decode_payload(&p))
                        {
                            Ok(rsp) if rsp.seq() == self.seq => return Ok(rsp),
                            Ok(_) | Err(_) => {
                                // Discard stale/duplicate seq or pre-sync boot garbage and keep scanning.
                                frame_buf.clear();
                                continue;
                            }
                        }
                    }
                    frame_buf.push(byte[0]);
                    if frame_buf.len() > 256 {
                        frame_buf.clear();
                    }
                }
                Ok(_) => bail!("serial EOF waiting for MCU"),
                Err(e) => return Err(e).context("serial timeout waiting for MCU"),
            }
        }
    }
}
