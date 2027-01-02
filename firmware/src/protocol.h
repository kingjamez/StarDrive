#pragma once
#include <stdint.h>
#include <stddef.h>

// StarDrive Binary Wire Protocol v1 — matches `crates/stardrive-proto/src/{cobs,packet}.rs` bit-for-bit!

static const uint8_t SD_PROTO_VERSION = 1;
static const uint8_t SD_FW_MAJOR      = 0;
static const uint8_t SD_FW_MINOR      = 1;
static const uint8_t SD_MAX_AXES      = 4;

enum SdCmd : uint8_t {
    CMD_PING          = 0x01,
    CMD_ENABLE_AXES   = 0x02,
    CMD_SET_VELOCITY  = 0x03,
    CMD_MOVE_REL      = 0x04,
    CMD_STOP          = 0x05,
    CMD_SET_LIMITS    = 0x06,
    CMD_CONFIG_TMC    = 0x07,
    CMD_GET_TELEMETRY = 0x08,
    CMD_HEARTBEAT     = 0x09,
    CMD_READ_TMC      = 0x0A,
    CMD_SET_WIFI      = 0x0B,
};

enum SdRsp : uint8_t {
    RSP_ACK       = 0x80,
    RSP_PONG      = 0x81,
    RSP_TELEMETRY = 0x88,
    RSP_TMC_REG   = 0x8A,
    RSP_ERROR     = 0xFF,
};

// Telemetry `fault_flags` bitmask (live TMC5160 / TMC2209 health & StallGuard)
static const uint8_t SD_FAULT_OTPW      = (1U << 0); // Over-temp pre-warning (~120C)
static const uint8_t SD_FAULT_OT        = (1U << 1); // Over-temp thermal shutdown (~150C)
static const uint8_t SD_FAULT_SHORT     = (1U << 2); // Coil short to GND or supply
static const uint8_t SD_FAULT_OPEN_LOAD = (1U << 3); // Open motor coil while running
static const uint8_t SD_FAULT_STALL     = (1U << 4); // TMC5160 StallGuard2 stall detected
static const uint8_t SD_FAULT_UV_CP     = (1U << 5); // Charge-pump undervoltage (VMOT missing)
static const uint8_t SD_FAULT_LIMIT     = (1U << 6); // Optional hardware limit switch triggered

// AxisLimits `flags` bitmask (backwards-compatible with v1 wire protocol)
static const uint8_t SD_LIM_INVERT_DIR      = (1U << 0);
static const uint8_t SD_LIM_USE_SOFT        = (1U << 1);
static const uint8_t SD_LIM_USE_HARD        = (1U << 2); // Optional hardware limit enforcement (default OFF)
static const uint8_t SD_LIM_ENDSTOP_ACT_HI  = (1U << 3); // 0=active-LOW (NO), 1=active-HIGH (NC fail-safe)
static const uint8_t SD_LIM_BLOCK_POS_DIR   = (1U << 4); // 0=block negative dir, 1=block positive dir
static const uint8_t SD_LIM_BLOCK_BOTH_DIRS = (1U << 5); // 1=halt both directions (e.g. shared limit loop)

enum SdWatchdogMode : uint8_t {
    WD_STRICT_FAST    = 0, // 350 ms deadman stop (GoTo slews & 60 Hz drone tracking)
    WD_SIDEREAL_COAST = 1, // 45 s gentle sidereal coast (Pi-free iPhone travel mode)
};

enum SdMotionState : uint8_t {
    STATE_IDLE          = 0,
    STATE_VELOCITY      = 1,
    STATE_RELATIVE_MOVE = 2,
    STATE_DECELERATING  = 3,
    STATE_FAULT         = 4,
};

static inline uint16_t sd_crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static inline size_t sd_cobs_encode(const uint8_t* in, size_t len, uint8_t* out) {
    size_t read_idx = 0;
    size_t write_idx = 1;
    size_t code_idx = 0;
    uint8_t code = 1;

    while (read_idx < len) {
        if (in[read_idx] == 0) {
            out[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            read_idx++;
        } else {
            out[write_idx++] = in[read_idx++];
            code++;
            if (code == 0xFF) {
                out[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
            }
        }
    }
    out[code_idx] = code;
    return write_idx;
}

static inline int sd_cobs_decode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap) {
    if (len == 0) return -1;
    size_t i = 0;
    size_t o = 0;
    while (i < len) {
        uint8_t code = in[i++];
        if (code == 0) return -1;
        size_t copy_len = (size_t)(code - 1);
        if (i + copy_len > len || o + copy_len > out_cap) return -1;
        for (size_t k = 0; k < copy_len; ++k) {
            out[o++] = in[i++];
        }
        if (code < 0xFF && i < len) {
            if (o >= out_cap) return -1;
            out[o++] = 0;
        }
    }
    return (int)o;
}

static inline size_t sd_frame_packet(const uint8_t* payload, size_t len, uint8_t* out) {
    uint8_t tmp[128];
    if (len + 2 > sizeof(tmp)) return 0;
    for (size_t i = 0; i < len; ++i) tmp[i] = payload[i];
    uint16_t crc = sd_crc16_ccitt(payload, len);
    tmp[len] = (uint8_t)(crc & 0xFF);
    tmp[len + 1] = (uint8_t)((crc >> 8) & 0xFF);
    size_t enc_len = sd_cobs_encode(tmp, len + 2, out);
    out[enc_len++] = 0x00;
    return enc_len;
}

static inline int sd_deframe_packet(const uint8_t* frame, size_t len, uint8_t* out, size_t out_cap) {
    if (len > 0 && frame[len - 1] == 0x00) len--;
    int raw_len = sd_cobs_decode(frame, len, out, out_cap);
    if (raw_len < 3) return -1;
    size_t payload_len = (size_t)(raw_len - 2);
    uint16_t rx_crc = (uint16_t)out[payload_len] | ((uint16_t)out[payload_len + 1] << 8);
    uint16_t calc_crc = sd_crc16_ccitt(out, payload_len);
    if (rx_crc != calc_crc) return -2;
    return (int)payload_len;
}

static inline int32_t sd_read_i32(const uint8_t* p) {
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return (int32_t)u;
}

static inline uint32_t sd_read_u32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint16_t sd_read_u16(const uint8_t* p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline void sd_write_u16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void sd_write_u32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline void sd_write_i32(uint8_t* p, int32_t v) {
    sd_write_u32(p, (uint32_t)v);
}
