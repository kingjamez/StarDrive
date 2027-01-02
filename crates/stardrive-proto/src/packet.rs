//! Binary packet definitions matching `firmware/src/protocol.h` byte-for-byte.

use anyhow::{bail, Result};
use serde::{Deserialize, Serialize};

pub const PROTOCOL_VERSION: u8 = 1;
pub const MAX_AXES: usize = 4; // 0=Az(X), 1=Alt(Y), 2=Derotator(Z), 3=Focuser(E0)
pub const Q16_ONE: f64 = 65536.0;

pub const CMD_PING: u8 = 0x01;
pub const CMD_ENABLE_AXES: u8 = 0x02;
pub const CMD_SET_VELOCITY: u8 = 0x03;
pub const CMD_MOVE_REL: u8 = 0x04;
pub const CMD_STOP: u8 = 0x05;
pub const CMD_SET_LIMITS: u8 = 0x06;
pub const CMD_CONFIG_TMC: u8 = 0x07;
pub const CMD_GET_TELEMETRY: u8 = 0x08;
pub const CMD_HEARTBEAT: u8 = 0x09;
pub const CMD_READ_TMC: u8 = 0x0A;
pub const CMD_SET_WIFI: u8 = 0x0B;

pub const RSP_ACK: u8 = 0x80;
pub const RSP_PONG: u8 = 0x81;
pub const RSP_TELEMETRY: u8 = 0x88;
pub const RSP_TMC_REG: u8 = 0x8A;
pub const RSP_ERROR: u8 = 0xFF;

pub const FAULT_OTPW: u8 = 1 << 0;
pub const FAULT_OT: u8 = 1 << 1;
pub const FAULT_SHORT: u8 = 1 << 2;
pub const FAULT_OPEN_LOAD: u8 = 1 << 3;
pub const FAULT_STALL: u8 = 1 << 4;
pub const FAULT_UV_CP: u8 = 1 << 5;
pub const FAULT_LIMIT: u8 = 1 << 6;

pub const LIM_INVERT_DIR: u8 = 1 << 0;
pub const LIM_USE_SOFT: u8 = 1 << 1;
pub const LIM_USE_HARD: u8 = 1 << 2;
pub const LIM_ENDSTOP_ACT_HI: u8 = 1 << 3;
pub const LIM_BLOCK_POS_DIR: u8 = 1 << 4;
pub const LIM_BLOCK_BOTH_DIRS: u8 = 1 << 5;

/// Watchdog profile enforced by the MCU when the host stops sending packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum WatchdogMode {
    /// Fast 350 ms deadman stop — used for GoTo slews and high-speed Drone Tracking!
    StrictFast = 0,
    /// Gentle 45 s sidereal coast — used in Pi-free iPhone travel mode so brief iOS switches
    /// don't jerk the eyepiece view before gracefully ramping to zero!
    SiderealCoast = 1,
}

impl WatchdogMode {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::SiderealCoast,
            _ => Self::StrictFast,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum MotionState {
    Idle = 0,
    Velocity = 1,
    RelativeMove = 2,
    Decelerating = 3,
    Fault = 4,
}

impl MotionState {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Velocity,
            2 => Self::RelativeMove,
            3 => Self::Decelerating,
            4 => Self::Fault,
            _ => Self::Idle,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct AxisLimits {
    pub axis: u8,
    pub max_vel_sps: u32,
    pub max_accel_sps2: u32,
    pub soft_min_steps: i32,
    pub soft_max_steps: i32,
    pub invert_dir: bool,
    pub use_soft_limits: bool,
    #[serde(default)]
    pub use_hard_limits: bool,
    #[serde(default)]
    pub endstop_active_high: bool,
    #[serde(default)]
    pub limit_block_pos_dir: bool,
    #[serde(default)]
    pub limit_block_both_dirs: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct DriverConfig {
    pub axis: u8,
    pub run_ma: u16,
    pub hold_ma: u16,
    pub microsteps: u16,
    /// True = TMC2209/5160 stealthChop (silent sidereal), False = spreadCycle (high-RPM drone torque!)
    pub stealth_chop: bool,
}

/// Host -> MCU commands.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Command {
    Ping,
    EnableAxes {
        enable_mask: u8,
    },
    SetVelocity {
        watchdog: WatchdogMode,
        /// Desired velocity per axis in steps/sec (encoded on wire as Q16.16 fixed point).
        vel_sps: [f64; MAX_AXES],
    },
    MoveRel {
        axis_mask: u8,
        delta_steps: [i32; MAX_AXES],
        max_vel_sps: u32,
        accel_sps2: u32,
    },
    Stop {
        hard: bool,
    },
    SetLimits(AxisLimits),
    ConfigDriver(DriverConfig),
    GetTelemetry,
    Heartbeat,
    ReadTmc { axis: u8, reg: u8 },
    SetWifi { ssid: String, password: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PongInfo {
    pub board_id: u16,
    pub fw_major: u8,
    pub fw_minor: u8,
    pub isr_tick_hz: u32,
    pub axis_count: u8,
    pub uptime_ms: u32,
}

impl PongInfo {
    pub fn board_name(&self) -> &'static str {
        match self.board_id {
            1 => "BigTreeTech E3 RRF v1.1 (STM32F407)",
            2 => "FYSETC E4 v1.0 (ESP32)",
            3 => "MKS TinyBee (ESP32)",
            4 => "BigTreeTech SKR Pico (RP2040)",
            5 => "OnStep MaxESP4 (ESP32)",
            6 => "OnStep MaxESP3 (ESP32 + TMC SPI)",
            99 => "StarDrive Physics MockMCU",
            _ => "Unknown StarDrive MCU",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Telemetry {
    pub state: MotionState,
    pub fault_flags: u8,
    pub endstop_mask: u8,
    pub enable_mask: u8,
    pub uptime_ms: u32,
    pub pos_steps: [i32; MAX_AXES],
    pub vel_sps: [f64; MAX_AXES],
}

impl Telemetry {
    pub fn fault_labels(&self) -> Vec<&'static str> {
        let mut out = Vec::new();
        if self.fault_flags & FAULT_OTPW != 0 { out.push("OTPW (Temp Warn)"); }
        if self.fault_flags & FAULT_OT != 0 { out.push("OVER-TEMP SHUTDOWN"); }
        if self.fault_flags & FAULT_SHORT != 0 { out.push("COIL SHORT"); }
        if self.fault_flags & FAULT_OPEN_LOAD != 0 { out.push("OPEN LOAD"); }
        if self.fault_flags & FAULT_STALL != 0 { out.push("STALLGUARD"); }
        if self.fault_flags & FAULT_UV_CP != 0 { out.push("NO VMOT (UV_CP)"); }
        if self.fault_flags & FAULT_LIMIT != 0 { out.push("LIMIT SWITCH"); }
        out
    }
}

/// MCU -> Host responses.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Response {
    Ack { seq: u8, cmd: u8 },
    Pong { seq: u8, info: PongInfo },
    Telemetry { seq: u8, telemetry: Telemetry },
    TmcReg {
        seq: u8,
        axis: u8,
        reg: u8,
        ok: bool,
        value: u32,
    },
    Error { seq: u8, code: u8 },
}

pub fn sps_to_q16(sps: f64) -> i32 {
    let scaled = (sps * Q16_ONE).round();
    scaled.clamp(i32::MIN as f64, i32::MAX as f64) as i32
}

pub fn q16_to_sps(q16: i32) -> f64 {
    (q16 as f64) / Q16_ONE
}

impl Command {
    pub fn encode_payload(&self, seq: u8) -> Vec<u8> {
        let mut buf = Vec::with_capacity(32);
        buf.push(PROTOCOL_VERSION);
        buf.push(seq);
        match *self {
            Command::Ping => buf.push(CMD_PING),
            Command::EnableAxes { enable_mask } => {
                buf.push(CMD_ENABLE_AXES);
                buf.push(enable_mask);
            }
            Command::SetVelocity { watchdog, vel_sps } => {
                buf.push(CMD_SET_VELOCITY);
                buf.push(watchdog as u8);
                for v in vel_sps {
                    buf.extend_from_slice(&sps_to_q16(v).to_le_bytes());
                }
            }
            Command::MoveRel {
                axis_mask,
                delta_steps,
                max_vel_sps,
                accel_sps2,
            } => {
                buf.push(CMD_MOVE_REL);
                buf.push(axis_mask);
                for d in delta_steps {
                    buf.extend_from_slice(&d.to_le_bytes());
                }
                buf.extend_from_slice(&max_vel_sps.to_le_bytes());
                buf.extend_from_slice(&accel_sps2.to_le_bytes());
            }
            Command::Stop { hard } => {
                buf.push(CMD_STOP);
                buf.push(if hard { 1 } else { 0 });
            }
            Command::SetLimits(lim) => {
                buf.push(CMD_SET_LIMITS);
                buf.push(lim.axis);
                buf.extend_from_slice(&lim.max_vel_sps.to_le_bytes());
                buf.extend_from_slice(&lim.max_accel_sps2.to_le_bytes());
                buf.extend_from_slice(&lim.soft_min_steps.to_le_bytes());
                buf.extend_from_slice(&lim.soft_max_steps.to_le_bytes());
                let flags = (if lim.invert_dir { LIM_INVERT_DIR } else { 0 })
                    | (if lim.use_soft_limits { LIM_USE_SOFT } else { 0 })
                    | (if lim.use_hard_limits { LIM_USE_HARD } else { 0 })
                    | (if lim.endstop_active_high { LIM_ENDSTOP_ACT_HI } else { 0 })
                    | (if lim.limit_block_pos_dir { LIM_BLOCK_POS_DIR } else { 0 })
                    | (if lim.limit_block_both_dirs { LIM_BLOCK_BOTH_DIRS } else { 0 });
                buf.push(flags);
            }
            Command::ConfigDriver(cfg) => {
                buf.push(CMD_CONFIG_TMC);
                buf.push(cfg.axis);
                buf.extend_from_slice(&cfg.run_ma.to_le_bytes());
                buf.extend_from_slice(&cfg.hold_ma.to_le_bytes());
                buf.extend_from_slice(&cfg.microsteps.to_le_bytes());
                buf.push(if cfg.stealth_chop { 1 } else { 0 });
            }
            Command::GetTelemetry => buf.push(CMD_GET_TELEMETRY),
            Command::Heartbeat => buf.push(CMD_HEARTBEAT),
            Command::ReadTmc { axis, reg } => {
                buf.push(CMD_READ_TMC);
                buf.push(axis);
                buf.push(reg);
            }
            Command::SetWifi { ref ssid, ref password } => {
                let sb = ssid.as_bytes();
                let pb = password.as_bytes();
                let sl = sb.len().min(32);
                let pl = pb.len().min(64);
                buf.push(CMD_SET_WIFI);
                buf.push(sl as u8);
                buf.push(pl as u8);
                buf.extend_from_slice(&sb[..sl]);
                buf.extend_from_slice(&pb[..pl]);
            }
        }
        buf
    }

    pub fn decode_payload(payload: &[u8]) -> Result<(u8, Self)> {
        if payload.len() < 3 {
            bail!("command payload too short");
        }
        if payload[0] != PROTOCOL_VERSION {
            bail!("unsupported protocol version {}", payload[0]);
        }
        let seq = payload[1];
        let cmd = payload[2];
        let body = &payload[3..];
        let parsed = match cmd {
            CMD_PING => Command::Ping,
            CMD_ENABLE_AXES => {
                if body.is_empty() {
                    bail!("ENABLE_AXES missing mask");
                }
                Command::EnableAxes {
                    enable_mask: body[0],
                }
            }
            CMD_SET_VELOCITY => {
                if body.len() < 1 + 4 * MAX_AXES {
                    bail!("SET_VELOCITY payload too short");
                }
                let watchdog = WatchdogMode::from_u8(body[0]);
                let mut vel_sps = [0.0; MAX_AXES];
                for i in 0..MAX_AXES {
                    let o = 1 + i * 4;
                    let q = i32::from_le_bytes(body[o..o + 4].try_into().unwrap());
                    vel_sps[i] = q16_to_sps(q);
                }
                Command::SetVelocity { watchdog, vel_sps }
            }
            CMD_MOVE_REL => {
                if body.len() < 1 + 4 * MAX_AXES + 8 {
                    bail!("MOVE_REL payload too short");
                }
                let axis_mask = body[0];
                let mut delta_steps = [0i32; MAX_AXES];
                for i in 0..MAX_AXES {
                    let o = 1 + i * 4;
                    delta_steps[i] = i32::from_le_bytes(body[o..o + 4].try_into().unwrap());
                }
                let mo = 1 + 4 * MAX_AXES;
                let max_vel_sps = u32::from_le_bytes(body[mo..mo + 4].try_into().unwrap());
                let accel_sps2 = u32::from_le_bytes(body[mo + 4..mo + 8].try_into().unwrap());
                Command::MoveRel {
                    axis_mask,
                    delta_steps,
                    max_vel_sps,
                    accel_sps2,
                }
            }
            CMD_STOP => {
                let hard = body.first().copied().unwrap_or(0) != 0;
                Command::Stop { hard }
            }
            CMD_SET_LIMITS => {
                if body.len() < 18 {
                    bail!("SET_LIMITS payload too short");
                }
                let flags = body[17];
                Command::SetLimits(AxisLimits {
                    axis: body[0],
                    max_vel_sps: u32::from_le_bytes(body[1..5].try_into().unwrap()),
                    max_accel_sps2: u32::from_le_bytes(body[5..9].try_into().unwrap()),
                    soft_min_steps: i32::from_le_bytes(body[9..13].try_into().unwrap()),
                    soft_max_steps: i32::from_le_bytes(body[13..17].try_into().unwrap()),
                    invert_dir: (flags & LIM_INVERT_DIR) != 0,
                    use_soft_limits: (flags & LIM_USE_SOFT) != 0,
                    use_hard_limits: (flags & LIM_USE_HARD) != 0,
                    endstop_active_high: (flags & LIM_ENDSTOP_ACT_HI) != 0,
                    limit_block_pos_dir: (flags & LIM_BLOCK_POS_DIR) != 0,
                    limit_block_both_dirs: (flags & LIM_BLOCK_BOTH_DIRS) != 0,
                })
            }
            CMD_CONFIG_TMC => {
                if body.len() < 8 {
                    bail!("CONFIG_TMC payload too short");
                }
                Command::ConfigDriver(DriverConfig {
                    axis: body[0],
                    run_ma: u16::from_le_bytes(body[1..3].try_into().unwrap()),
                    hold_ma: u16::from_le_bytes(body[3..5].try_into().unwrap()),
                    microsteps: u16::from_le_bytes(body[5..7].try_into().unwrap()),
                    stealth_chop: body[7] != 0,
                })
            }
            CMD_GET_TELEMETRY => Command::GetTelemetry,
            CMD_HEARTBEAT => Command::Heartbeat,
            CMD_READ_TMC => {
                if body.len() < 2 {
                    bail!("READ_TMC payload too short");
                }
                Command::ReadTmc {
                    axis: body[0],
                    reg: body[1],
                }
            }
            CMD_SET_WIFI => {
                if body.len() < 2 {
                    bail!("SET_WIFI payload too short");
                }
                let sl = body[0] as usize;
                let pl = body[1] as usize;
                if body.len() < 2 + sl + pl {
                    bail!("SET_WIFI truncated");
                }
                let ssid = String::from_utf8_lossy(&body[2..2 + sl]).to_string();
                let password = String::from_utf8_lossy(&body[2 + sl..2 + sl + pl]).to_string();
                Command::SetWifi { ssid, password }
            }
            other => bail!("unknown command 0x{other:02X}"),
        };
        Ok((seq, parsed))
    }
}

impl Response {
    pub fn seq(&self) -> u8 {
        match *self {
            Response::Ack { seq, .. }
            | Response::Pong { seq, .. }
            | Response::Telemetry { seq, .. }
            | Response::TmcReg { seq, .. }
            | Response::Error { seq, .. } => seq,
        }
    }

    pub fn encode_payload(&self) -> Vec<u8> {
        let mut buf = Vec::with_capacity(48);
        buf.push(PROTOCOL_VERSION);
        match *self {
            Response::Ack { seq, cmd } => {
                buf.push(seq);
                buf.push(RSP_ACK);
                buf.push(cmd);
            }
            Response::Pong { seq, ref info } => {
                buf.push(seq);
                buf.push(RSP_PONG);
                buf.extend_from_slice(&info.board_id.to_le_bytes());
                buf.push(info.fw_major);
                buf.push(info.fw_minor);
                buf.extend_from_slice(&info.isr_tick_hz.to_le_bytes());
                buf.push(info.axis_count);
                buf.extend_from_slice(&info.uptime_ms.to_le_bytes());
            }
            Response::Telemetry { seq, ref telemetry } => {
                buf.push(seq);
                buf.push(RSP_TELEMETRY);
                buf.push(telemetry.state as u8);
                buf.push(telemetry.fault_flags);
                buf.push(telemetry.endstop_mask);
                buf.push(telemetry.enable_mask);
                buf.extend_from_slice(&telemetry.uptime_ms.to_le_bytes());
                for p in telemetry.pos_steps {
                    buf.extend_from_slice(&p.to_le_bytes());
                }
                for v in telemetry.vel_sps {
                    buf.extend_from_slice(&sps_to_q16(v).to_le_bytes());
                }
            }
            Response::TmcReg {
                seq,
                axis,
                reg,
                ok,
                value,
            } => {
                buf.push(seq);
                buf.push(RSP_TMC_REG);
                buf.push(axis);
                buf.push(reg);
                buf.push(if ok { 1 } else { 0 });
                buf.extend_from_slice(&value.to_le_bytes());
            }
            Response::Error { seq, code } => {
                buf.push(seq);
                buf.push(RSP_ERROR);
                buf.push(code);
            }
        }
        buf
    }

    pub fn decode_payload(payload: &[u8]) -> Result<Self> {
        if payload.len() < 3 {
            bail!("response payload too short");
        }
        if payload[0] != PROTOCOL_VERSION {
            bail!("unsupported response version {}", payload[0]);
        }
        let seq = payload[1];
        let kind = payload[2];
        let body = &payload[3..];
        match kind {
            RSP_ACK => {
                let cmd = body.first().copied().unwrap_or(0);
                Ok(Response::Ack { seq, cmd })
            }
            RSP_PONG => {
                if body.len() < 13 {
                    bail!("PONG payload too short");
                }
                Ok(Response::Pong {
                    seq,
                    info: PongInfo {
                        board_id: u16::from_le_bytes(body[0..2].try_into().unwrap()),
                        fw_major: body[2],
                        fw_minor: body[3],
                        isr_tick_hz: u32::from_le_bytes(body[4..8].try_into().unwrap()),
                        axis_count: body[8],
                        uptime_ms: u32::from_le_bytes(body[9..13].try_into().unwrap()),
                    },
                })
            }
            RSP_TELEMETRY => {
                if body.len() < 8 + 8 * MAX_AXES {
                    bail!("TELEMETRY payload too short");
                }
                let state = MotionState::from_u8(body[0]);
                let fault_flags = body[1];
                let endstop_mask = body[2];
                let enable_mask = body[3];
                let uptime_ms = u32::from_le_bytes(body[4..8].try_into().unwrap());
                let mut pos_steps = [0i32; MAX_AXES];
                let mut vel_sps = [0.0; MAX_AXES];
                for i in 0..MAX_AXES {
                    let po = 8 + i * 4;
                    pos_steps[i] = i32::from_le_bytes(body[po..po + 4].try_into().unwrap());
                }
                for i in 0..MAX_AXES {
                    let vo = 8 + 4 * MAX_AXES + i * 4;
                    let q = i32::from_le_bytes(body[vo..vo + 4].try_into().unwrap());
                    vel_sps[i] = q16_to_sps(q);
                }
                Ok(Response::Telemetry {
                    seq,
                    telemetry: Telemetry {
                        state,
                        fault_flags,
                        endstop_mask,
                        enable_mask,
                        uptime_ms,
                        pos_steps,
                        vel_sps,
                    },
                })
            }
            RSP_TMC_REG => {
                if body.len() < 7 {
                    bail!("TMC_REG payload too short");
                }
                Ok(Response::TmcReg {
                    seq,
                    axis: body[0],
                    reg: body[1],
                    ok: body[2] != 0,
                    value: u32::from_le_bytes(body[3..7].try_into().unwrap()),
                })
            }
            RSP_ERROR => {
                let code = body.first().copied().unwrap_or(1);
                Ok(Response::Error { seq, code })
            }
            other => bail!("unknown response type 0x{other:02X}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_and_telemetry_binary_roundtrip() {
        let cmd = Command::SetVelocity {
            watchdog: WatchdogMode::SiderealCoast,
            vel_sps: [12.3456, -0.00417, 1500.5, 0.0],
        };
        let bytes = cmd.encode_payload(42);
        let (seq, dec) = Command::decode_payload(&bytes).unwrap();
        assert_eq!(seq, 42);
        match dec {
            Command::SetVelocity { watchdog, vel_sps } => {
                assert_eq!(watchdog, WatchdogMode::SiderealCoast);
                assert!((vel_sps[0] - 12.3456).abs() < 0.0001);
                assert!((vel_sps[1] + 0.00417).abs() < 0.0001);
                assert!((vel_sps[2] - 1500.5).abs() < 0.0001);
            }
            _ => panic!("wrong variant"),
        }

        let rsp = Response::Telemetry {
            seq: 7,
            telemetry: Telemetry {
                state: MotionState::Velocity,
                fault_flags: 0,
                endstop_mask: 0b0010,
                enable_mask: 0b0011,
                uptime_ms: 987654,
                pos_steps: [123456, -45678, 0, 12],
                vel_sps: [44.25, -18.75, 0.0, 0.0],
            },
        };
        let rbytes = rsp.encode_payload();
        let rdec = Response::decode_payload(&rbytes).unwrap();
        match rdec {
            Response::Telemetry { seq, telemetry } => {
                assert_eq!(seq, 7);
                assert_eq!(telemetry.state, MotionState::Velocity);
                assert_eq!(telemetry.pos_steps, [123456, -45678, 0, 12]);
                assert!((telemetry.vel_sps[0] - 44.25).abs() < 0.001);
            }
            _ => panic!("wrong response"),
        }
    }
}
