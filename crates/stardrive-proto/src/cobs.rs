//! COBS (Consistent Overhead Byte Stuffing) + CRC-16/CCITT-FALSE packet framing.
//! Zero-delimiter framing guarantees clean resynchronization on noisy USB-Serial or UDP links.

use anyhow::{bail, Result};

/// Standard CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
/// Matches `firmware/src/protocol.h` bit-for-bit.
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Encode raw bytes using COBS (output contains NO `0x00` bytes).
pub fn cobs_encode(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + input.len() / 254 + 2);
    out.push(0); // placeholder for first code byte
    let mut code_idx = 0usize;
    let mut code: u8 = 1;

    for &b in input {
        if b == 0 {
            out[code_idx] = code;
            code_idx = out.len();
            out.push(0);
            code = 1;
        } else {
            out.push(b);
            code += 1;
            if code == 0xFF {
                out[code_idx] = code;
                code_idx = out.len();
                out.push(0);
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    out
}

/// Decode COBS bytes (excluding trailing `0x00` delimiter).
pub fn cobs_decode(input: &[u8]) -> Result<Vec<u8>> {
    if input.is_empty() {
        bail!("empty COBS frame");
    }
    let mut out = Vec::with_capacity(input.len());
    let mut i = 0usize;
    while i < input.len() {
        let code = input[i] as usize;
        if code == 0 {
            bail!("unexpected 0x00 inside COBS frame");
        }
        i += 1;
        let copy_len = code - 1;
        if i + copy_len > input.len() {
            bail!("truncated COBS frame");
        }
        out.extend_from_slice(&input[i..i + copy_len]);
        i += copy_len;
        if code < 0xFF && i < input.len() {
            out.push(0);
        }
    }
    Ok(out)
}

/// Append CRC-16/CCITT-FALSE, COBS-encode, and terminate with `0x00`.
pub fn frame_packet(payload: &[u8]) -> Vec<u8> {
    let crc = crc16_ccitt(payload);
    let mut with_crc = Vec::with_capacity(payload.len() + 2);
    with_crc.extend_from_slice(payload);
    with_crc.extend_from_slice(&crc.to_le_bytes());
    let mut framed = cobs_encode(&with_crc);
    framed.push(0x00);
    framed
}

/// Decode a single COBS frame (with or without trailing `0x00`) and verify CRC-16.
pub fn deframe_packet(frame: &[u8]) -> Result<Vec<u8>> {
    let trimmed = if frame.last() == Some(&0x00) {
        &frame[..frame.len() - 1]
    } else {
        frame
    };
    let raw = cobs_decode(trimmed)?;
    if raw.len() < 3 {
        bail!("frame too short ({} bytes)", raw.len());
    }
    let split = raw.len() - 2;
    let payload = &raw[..split];
    let rx_crc = u16::from_le_bytes([raw[split], raw[split + 1]]);
    let calc_crc = crc16_ccitt(payload);
    if rx_crc != calc_crc {
        bail!("CRC mismatch: rx=0x{rx_crc:04X}, calc=0x{calc_crc:04X}");
    }
    Ok(payload.to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cobs_crc_roundtrip_with_zeros() {
        let payloads: [&[u8]; 4] = [
            &[1, 0, 1],
            &[0, 0, 0, 0, 0],
            &[1, 2, 3, 4, 5, 0, 255, 0, 42],
            &[0xAA; 300],
        ];
        for p in payloads {
            let framed = frame_packet(p);
            assert_eq!(framed.last(), Some(&0x00));
            assert!(!framed[..framed.len() - 1].contains(&0x00));
            let decoded = deframe_packet(&framed).expect("valid frame");
            assert_eq!(decoded, p);
        }
    }
}
