#pragma once
// ============================================================================
// StarDrive Portable Zero-Heap C++17 Multi-Star Autoguider & Field Derotator
// Target: ESP32-P4 (400 MHz Dual-Core RISC-V + MIPI-CSI RPi Camera) & Host C++
//
// - Zero dynamic allocation (no malloc/new), ~4 KB static SRAM footprint
// - Fast histogram-based background median & MAD estimation (O(W*H/16))
// - Sub-pixel multi-star centroiding with single-pixel hot-pixel rejection
// - Arbitrary-angle / mirrored-parity (OAG prism) 2x2 Jacobian calibration
// - SNR-weighted 2D Kabsch/Procrustes rigid alignment (dx, dy, dtheta)
// - Hysteresis + deadband + anti-windup PI velocity trim (Az, Alt, Derotator)
// - Bit-exact StarDrive binary COBS+CRC16 CMD_SET_VELOCITY packet builder
// ============================================================================

#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include "protocol.h"

namespace stardrive {

static constexpr int kMaxGuideStars = 12;
static constexpr int kRmsWindowLen  = 60;
static constexpr double kPi         = 3.14159265358979323846;
static constexpr double kRadToDeg   = 180.0 / kPi;
static constexpr double kQ16One     = 65536.0;

struct GuideStar {
    float x = 0.0f;
    float y = 0.0f;
    float flux = 0.0f;
    float peak = 0.0f;
    float snr = 0.0f;
    float hfr_px = 0.0f;
};

struct StarDetectConfig {
    float snr_threshold = 6.0f;
    float min_peak_above_bg = 12.0f;
    float saturation_level = 250.0f;
    int aperture_radius = 4;
    int min_separation_px = 10;
    int max_stars = kMaxGuideStars;
    int border_margin = 10;
};

struct GuideCameraCalibration {
    bool valid = false;
    // Row-major 2x2 Jacobian:
    //   d_az_deg  = m[0] * dx_px + m[1] * dy_px
    //   d_alt_deg = m[2] * dx_px + m[3] * dy_px
    double deg_per_px_matrix[4] = {0.0, 0.0, 0.0, 0.0};
    double arcsec_per_px = 0.0;
    double camera_angle_deg = 0.0;
    bool mirrored_parity = false;
    double orthogonality_deg = 90.0;

    inline void px_to_mount_deg(double dx_px, double dy_px, double& out_az_deg, double& out_alt_deg) const {
        out_az_deg  = deg_per_px_matrix[0] * dx_px + deg_per_px_matrix[1] * dy_px;
        out_alt_deg = deg_per_px_matrix[2] * dx_px + deg_per_px_matrix[3] * dy_px;
    }
};

struct GuiderConfig {
    StarDetectConfig detect;
    double search_radius_px = 18.0;
    double min_move_arcsec = 0.25;
    double kp_az = 0.85;
    double kp_alt = 0.85;
    double kp_rot = 0.65;
    double ki_az = 0.20;
    double ki_alt = 0.20;
    double ki_rot = 0.12;
    double max_integral_dps = 0.025;
    double max_trim_dps = 0.05;
    double hysteresis = 0.15;
    bool enable_rotator_guiding = true;
};

enum class GuiderState : uint8_t {
    Idle = 0,
    LockedGuiding = 1,
    StarLostCoasting = 2,
};

struct GuideVelocityTrim {
    double az_dps = 0.0;
    double alt_dps = 0.0;
    double rot_dps = 0.0;
};

struct GuiderTelemetry {
    GuiderState state = GuiderState::Idle;
    int locked_stars = 0;
    int reference_stars = 0;
    double mean_snr = 0.0;
    double mean_hfr_px = 0.0;
    double err_az_arcsec = 0.0;
    double err_alt_arcsec = 0.0;
    double err_rot_deg = 0.0;
    double rms_az_arcsec = 0.0;
    double rms_alt_arcsec = 0.0;
    double rms_total_arcsec = 0.0;
    double rms_rot_deg = 0.0;
    GuideVelocityTrim trim;
    uint32_t frame_count = 0;
};

struct MountVelocityScale {
    double az_steps_per_deg = 3180.0;
    double alt_steps_per_deg = 2640.0;
    double rot_steps_per_deg = 800.0;
    double az_polarity = 1.0;
    double alt_polarity = -1.0;
    double rot_polarity = 1.0;
};

// ============================================================================
// Calibrate guide camera 2x2 Jacobian from two known mount nudges (Az & Alt).
// Works at any camera angle (0-360 deg) and either parity (straight or OAG).
// ============================================================================
inline bool calibrate_guide_camera(
    double az_nudge_deg,
    double az_shift_x,
    double az_shift_y,
    double alt_nudge_deg,
    double alt_shift_x,
    double alt_shift_y,
    GuideCameraCalibration& out
) {
    out = GuideCameraCalibration{};
    if (fabs(az_nudge_deg) < 1e-4 || fabs(alt_nudge_deg) < 1e-4) return false;

    const double p00 = az_shift_x / az_nudge_deg;
    const double p10 = az_shift_y / az_nudge_deg;
    const double p01 = alt_shift_x / alt_nudge_deg;
    const double p11 = alt_shift_y / alt_nudge_deg;

    const double n_az = hypot(p00, p10);
    const double n_alt = hypot(p01, p11);
    if (n_az < 5.0 || n_alt < 5.0) return false;

    const double det = p00 * p11 - p01 * p10;
    if (fabs(det) < 1e-6) return false;

    const double inv_det = 1.0 / det;
    out.deg_per_px_matrix[0] =  p11 * inv_det;
    out.deg_per_px_matrix[1] = -p01 * inv_det;
    out.deg_per_px_matrix[2] = -p10 * inv_det;
    out.deg_per_px_matrix[3] =  p00 * inv_det;

    const double avg_px_per_deg = 0.5 * (n_az + n_alt);
    out.arcsec_per_px = 3600.0 / avg_px_per_deg;
    double ang = atan2(p10, p00) * kRadToDeg;
    if (ang < 0.0) ang += 360.0;
    out.camera_angle_deg = ang;
    out.mirrored_parity = (det < 0.0);

    double cos_o = (p00 * p01 + p10 * p11) / (n_az * n_alt);
    if (cos_o > 1.0) cos_o = 1.0;
    if (cos_o < -1.0) cos_o = -1.0;
    out.orthogonality_deg = acos(cos_o) * kRadToDeg;
    out.valid = true;
    return true;
}

// ============================================================================
// Build a bit-exact StarDrive COBS+CRC16 CMD_SET_VELOCITY frame for UART TX
// directly to MaxESP3 / BTT E3 RRF / FYSETC E4 motor controllers!
// ============================================================================
inline size_t build_set_velocity_frame(
    uint8_t seq,
    SdWatchdogMode wd_mode,
    const MountVelocityScale& scale,
    double base_az_dps,
    double base_alt_dps,
    double base_rot_dps,
    const GuideVelocityTrim& trim,
    uint8_t* out_frame_buf // must be >= 32 bytes
) {
    const double az_sps  = (base_az_dps  + trim.az_dps)  * scale.az_steps_per_deg  * scale.az_polarity;
    const double alt_sps = (base_alt_dps + trim.alt_dps) * scale.alt_steps_per_deg * scale.alt_polarity;
    const double rot_sps = (base_rot_dps + trim.rot_dps) * scale.rot_steps_per_deg * scale.rot_polarity;
    const double vels_sps[SD_MAX_AXES] = { az_sps, alt_sps, rot_sps, 0.0 };

    uint8_t payload[3 + 1 + 4 * SD_MAX_AXES];
    payload[0] = SD_PROTO_VERSION;
    payload[1] = seq;
    payload[2] = CMD_SET_VELOCITY;
    payload[3] = static_cast<uint8_t>(wd_mode);

    for (int i = 0; i < SD_MAX_AXES; ++i) {
        double scaled = round(vels_sps[i] * kQ16One);
        if (scaled >  2147483647.0) scaled =  2147483647.0;
        if (scaled < -2147483648.0) scaled = -2147483648.0;
        sd_write_i32(payload + 4 + i * 4, static_cast<int32_t>(scaled));
    }
    return sd_frame_packet(payload, sizeof(payload), out_frame_buf);
}

// ============================================================================
// Main Zero-Heap Autoguider Engine
// ============================================================================
class StarDriveGuiderCore {
public:
    GuiderConfig config;
    GuideCameraCalibration calibration;

    StarDriveGuiderCore() = default;

    void configure(const GuiderConfig& cfg, const GuideCameraCalibration& cal, int width, int height) {
        config = cfg;
        calibration = cal;
        frame_cx_ = width * 0.5;
        frame_cy_ = height * 0.5;
        reset_state();
    }

    void stop() {
        state_ = GuiderState::Idle;
        ref_count_ = 0;
        prev_trim_ = GuideVelocityTrim{};
    }

    GuiderState state() const { return state_; }
    const GuiderTelemetry& last_telemetry() const { return last_tel_; }

    // Zero-heap GRAY8 sub-pixel multi-star detector with hot-pixel rejection.
    static int detect_stars_u8(
        const uint8_t* frame,
        int width,
        int height,
        const StarDetectConfig& cfg,
        GuideStar* out_stars,
        int out_cap
    ) {
        if (!frame || !out_stars || out_cap <= 0 || width < 32 || height < 32) return 0;

        // 1. Fast 256-bin histogram background median & MAD on 4x4 strided grid (zero sorting!)
        uint32_t hist[256] = {};
        uint32_t total_samples = 0;
        for (int y = 0; y < height; y += 4) {
            const uint8_t* row = frame + y * width;
            for (int x = 0; x < width; x += 4) {
                hist[row[x]]++;
                total_samples++;
            }
        }
        if (total_samples == 0) return 0;

        int bg_med = 0;
        uint32_t acc = 0;
        const uint32_t half = total_samples / 2;
        for (int v = 0; v < 256; ++v) {
            acc += hist[v];
            if (acc >= half) {
                bg_med = v;
                break;
            }
        }

        uint32_t dev_hist[256] = {};
        for (int v = 0; v < 256; ++v) {
            int d = (v >= bg_med) ? (v - bg_med) : (bg_med - v);
            dev_hist[d] += hist[v];
        }
        int mad = 0;
        acc = 0;
        for (int d = 0; d < 256; ++d) {
            acc += dev_hist[d];
            if (acc >= half) {
                mad = d;
                break;
            }
        }

        const float sigma = (mad > 0) ? (1.4826f * static_cast<float>(mad)) : 1.0f;
        const float thresh_above = fmaxf(cfg.snr_threshold * sigma, cfg.min_peak_above_bg);
        const float abs_thresh = static_cast<float>(bg_med) + thresh_above;

        const int margin = (cfg.border_margin > cfg.aperture_radius + 3)
            ? cfg.border_margin
            : (cfg.aperture_radius + 3);
        const int r = cfg.aperture_radius;
        const int max_out = (cfg.max_stars < out_cap) ? cfg.max_stars : out_cap;
        const float min_sep2 = static_cast<float>(cfg.min_separation_px * cfg.min_separation_px);

        int count = 0;

        for (int y = margin; y < height - margin; ++y) {
            const uint8_t* row = frame + y * width;
            for (int x = margin; x < width - margin; ++x) {
                const float val = static_cast<float>(row[x]);
                if (val < abs_thresh || val >= cfg.saturation_level) continue;

                // 3x3 strict local maximum + single-pixel hot-pixel rejection!
                bool is_max = true;
                int warm_neighbors = 0;
                const float neighbor_floor = static_cast<float>(bg_med) + 0.18f * (val - static_cast<float>(bg_med));
                for (int dy = -1; dy <= 1 && is_max; ++dy) {
                    const uint8_t* nrow = frame + (y + dy) * width;
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const float nv = static_cast<float>(nrow[x + dx]);
                        if (nv > val) {
                            is_max = false;
                            break;
                        }
                        if (nv >= neighbor_floor) warm_neighbors++;
                    }
                }
                if (!is_max || warm_neighbors < 2) continue;

                // Local sky ring estimate at radius (r + 2)
                float ring_sum = 0.0f;
                int ring_n = 0;
                const int rr = r + 2;
                for (int d = -rr; d <= rr; ++d) {
                    ring_sum += frame[(y - rr) * width + (x + d)];
                    ring_sum += frame[(y + rr) * width + (x + d)];
                    ring_sum += frame[(y + d) * width + (x - rr)];
                    ring_sum += frame[(y + d) * width + (x + rr)];
                    ring_n += 4;
                }
                const float local_bg = (ring_n > 0) ? (ring_sum / static_cast<float>(ring_n)) : static_cast<float>(bg_med);

                // Aperture sub-pixel centroid & HFR
                double sum_w = 0.0, sum_x = 0.0, sum_y = 0.0;
                bool saturated = false;
                for (int dy = -r; dy <= r; ++dy) {
                    const uint8_t* arow = frame + (y + dy) * width;
                    for (int dx = -r; dx <= r; ++dx) {
                        if (dx * dx + dy * dy > r * r + 1) continue;
                        const float pv = static_cast<float>(arow[x + dx]);
                        if (pv >= cfg.saturation_level) {
                            saturated = true;
                            break;
                        }
                        const float w = pv - local_bg;
                        if (w > 0.0f) {
                            sum_w += w;
                            sum_x += w * static_cast<double>(x + dx);
                            sum_y += w * static_cast<double>(y + dy);
                        }
                    }
                    if (saturated) break;
                }
                if (saturated || sum_w <= 1e-3) continue;

                const double cx = sum_x / sum_w;
                const double cy = sum_y / sum_w;
                double sum_wr = 0.0;
                for (int dy = -r; dy <= r; ++dy) {
                    const uint8_t* arow = frame + (y + dy) * width;
                    for (int dx = -r; dx <= r; ++dx) {
                        if (dx * dx + dy * dy > r * r + 1) continue;
                        const float w = static_cast<float>(arow[x + dx]) - local_bg;
                        if (w > 0.0f) {
                            sum_wr += w * hypot((x + dx) - cx, (y + dy) - cy);
                        }
                    }
                }

                GuideStar s;
                s.x = static_cast<float>(cx);
                s.y = static_cast<float>(cy);
                s.flux = static_cast<float>(sum_w);
                s.peak = val - local_bg;
                s.snr = s.peak / sigma;
                s.hfr_px = static_cast<float>(sum_wr / sum_w);
                if (s.snr < cfg.snr_threshold || s.hfr_px < 0.45f) continue;

                // Non-max suppression against already accepted stars
                int replace_idx = -1;
                bool suppressed = false;
                for (int i = 0; i < count; ++i) {
                    const float dx = out_stars[i].x - s.x;
                    const float dy = out_stars[i].y - s.y;
                    if (dx * dx + dy * dy < min_sep2) {
                        if (s.flux > out_stars[i].flux) {
                            replace_idx = i;
                        } else {
                            suppressed = true;
                        }
                        break;
                    }
                }
                if (suppressed) continue;

                if (replace_idx >= 0) {
                    out_stars[replace_idx] = s;
                } else if (count < max_out) {
                    out_stars[count++] = s;
                } else {
                    // Replace weakest star if this star is brighter
                    int min_idx = 0;
                    for (int i = 1; i < count; ++i) {
                        if (out_stars[i].flux < out_stars[min_idx].flux) min_idx = i;
                    }
                    if (s.flux > out_stars[min_idx].flux) {
                        out_stars[min_idx] = s;
                    }
                }
            }
        }

        // Insertion sort descending by flux (tiny N <= 12)
        for (int i = 1; i < count; ++i) {
            GuideStar key = out_stars[i];
            int j = i - 1;
            while (j >= 0 && out_stars[j].flux < key.flux) {
                out_stars[j + 1] = out_stars[j];
                --j;
            }
            out_stars[j + 1] = key;
        }
        return count;
    }

    int lock_from_frame_u8(const uint8_t* frame, int width, int height) {
        frame_cx_ = width * 0.5;
        frame_cy_ = height * 0.5;
        GuideStar tmp[kMaxGuideStars];
        const int n = detect_stars_u8(frame, width, height, config.detect, tmp, kMaxGuideStars);
        return lock_stars(tmp, n);
    }

    int lock_stars(const GuideStar* stars, int count) {
        reset_state();
        if (!stars || count <= 0) return 0;
        ref_count_ = (count < kMaxGuideStars) ? count : kMaxGuideStars;
        for (int i = 0; i < ref_count_; ++i) ref_stars_[i] = stars[i];
        state_ = GuiderState::LockedGuiding;
        return ref_count_;
    }

    GuiderTelemetry process_frame_u8(const uint8_t* frame, int width, int height, double dt_s) {
        GuideStar cur[kMaxGuideStars];
        const int n = detect_stars_u8(frame, width, height, config.detect, cur, kMaxGuideStars);
        return process_stars(cur, n, dt_s);
    }

    GuiderTelemetry process_stars(const GuideStar* cur_stars, int cur_count, double dt_s) {
        frame_count_++;
        const double dt = clampd(dt_s, 0.01, 5.0);

        if (ref_count_ <= 0 || !calibration.valid) {
            last_tel_ = GuiderTelemetry{};
            last_tel_.frame_count = frame_count_;
            return last_tel_;
        }

        // 1. Nearest-neighbor star matching within search_radius_px
        const double r2_max = config.search_radius_px * config.search_radius_px;
        struct Pair {
            GuideStar r;
            GuideStar c;
            double w;
        };
        Pair pairs[kMaxGuideStars];
        int pair_n = 0;

        for (int i = 0; i < ref_count_; ++i) {
            int best_j = -1;
            double best_d2 = r2_max;
            for (int j = 0; j < cur_count; ++j) {
                const double dx = cur_stars[j].x - ref_stars_[i].x;
                const double dy = cur_stars[j].y - ref_stars_[i].y;
                const double d2 = dx * dx + dy * dy;
                if (d2 <= best_d2) {
                    best_d2 = d2;
                    best_j = j;
                }
            }
            if (best_j >= 0 && pair_n < kMaxGuideStars) {
                pairs[pair_n++] = Pair{
                    ref_stars_[i],
                    cur_stars[best_j],
                    clampd(static_cast<double>(cur_stars[best_j].snr), 1.0, 50.0)
                };
            }
        }

        // Robust median-shift outlier rejection when >= 4 stars matched
        if (pair_n >= 4) {
            double dxs[kMaxGuideStars], dys[kMaxGuideStars];
            for (int i = 0; i < pair_n; ++i) {
                dxs[i] = pairs[i].c.x - pairs[i].r.x;
                dys[i] = pairs[i].c.y - pairs[i].r.y;
            }
            insertion_sort(dxs, pair_n);
            insertion_sort(dys, pair_n);
            const double mx = dxs[pair_n / 2];
            const double my = dys[pair_n / 2];
            int kept = 0;
            for (int i = 0; i < pair_n; ++i) {
                const double ex = (pairs[i].c.x - pairs[i].r.x) - mx;
                const double ey = (pairs[i].c.y - pairs[i].r.y) - my;
                if (ex * ex + ey * ey <= 16.0) {
                    pairs[kept++] = pairs[i];
                }
            }
            if (kept > 0) pair_n = kept;
        }

        if (pair_n == 0) {
            state_ = GuiderState::StarLostCoasting;
            prev_trim_.az_dps  *= 0.5;
            prev_trim_.alt_dps *= 0.5;
            prev_trim_.rot_dps *= 0.5;
            GuiderTelemetry tel{};
            tel.state = state_;
            tel.reference_stars = ref_count_;
            tel.rms_az_arcsec = calc_rms(hist_az_, hist_len_);
            tel.rms_alt_arcsec = calc_rms(hist_alt_, hist_len_);
            tel.rms_total_arcsec = hypot(tel.rms_az_arcsec, tel.rms_alt_arcsec);
            tel.rms_rot_deg = calc_rms(hist_rot_, hist_len_);
            tel.trim = prev_trim_;
            tel.frame_count = frame_count_;
            last_tel_ = tel;
            return tel;
        }

        state_ = GuiderState::LockedGuiding;

        // 2. SNR-weighted 2D Procrustes / Kabsch rigid alignment (dx, dy, dtheta)
        double sum_w = 0.0, rx_m = 0.0, ry_m = 0.0, cx_m = 0.0, cy_m = 0.0;
        double sum_snr = 0.0, sum_hfr = 0.0;
        for (int i = 0; i < pair_n; ++i) {
            const double w = pairs[i].w;
            sum_w += w;
            rx_m += w * pairs[i].r.x;
            ry_m += w * pairs[i].r.y;
            cx_m += w * pairs[i].c.x;
            cy_m += w * pairs[i].c.y;
            sum_snr += pairs[i].c.snr;
            sum_hfr += pairs[i].c.hfr_px;
        }
        rx_m /= sum_w;
        ry_m /= sum_w;
        cx_m /= sum_w;
        cy_m /= sum_w;

        double dtheta_rad = 0.0;
        if (pair_n >= 2) {
            double dot = 0.0, cross = 0.0, spread_sq = 0.0;
            for (int i = 0; i < pair_n; ++i) {
                const double w = pairs[i].w;
                const double prx = pairs[i].r.x - rx_m;
                const double pry = pairs[i].r.y - ry_m;
                const double pcx = pairs[i].c.x - cx_m;
                const double pcy = pairs[i].c.y - cy_m;
                dot += w * (prx * pcx + pry * pcy);
                cross += w * (prx * pcy - pry * pcx);
                spread_sq += w * (prx * prx + pry * pry);
            }
            if (spread_sq > 100.0 * sum_w) {
                dtheta_rad = atan2(cross, dot);
            }
        }

        const double cos_t = cos(dtheta_rad);
        const double sin_t = sin(dtheta_rad);
        const double ox = frame_cx_ - rx_m;
        const double oy = frame_cy_ - ry_m;
        const double dx_px = (cx_m + cos_t * ox - sin_t * oy) - frame_cx_;
        const double dy_px = (cy_m + sin_t * ox + cos_t * oy) - frame_cy_;

        // 3. Map guide pixel shift -> mount angular error via calibrated 2x2 Jacobian
        double err_az_deg = 0.0, err_alt_deg = 0.0;
        calibration.px_to_mount_deg(dx_px, dy_px, err_az_deg, err_alt_deg);
        const double err_az_arcsec = err_az_deg * 3600.0;
        const double err_alt_arcsec = err_alt_deg * 3600.0;
        const double parity_sign = calibration.mirrored_parity ? -1.0 : 1.0;
        const double err_rot_deg = parity_sign * dtheta_rad * kRadToDeg;

        push_rms_sample(err_az_arcsec, err_alt_arcsec, err_rot_deg);

        // 4. Deadband + Anti-Windup PI velocity trim
        const double db_deg = config.min_move_arcsec / 3600.0;
        const double eff_az  = apply_deadband(err_az_deg, db_deg);
        const double eff_alt = apply_deadband(err_alt_deg, db_deg);
        const double eff_rot = apply_deadband(err_rot_deg, 0.01);

        const double icap = config.max_integral_dps;
        int_az_dps_  = clampd(int_az_dps_  - config.ki_az  * eff_az  * dt, -icap, icap);
        int_alt_dps_ = clampd(int_alt_dps_ - config.ki_alt * eff_alt * dt, -icap, icap);
        if (config.enable_rotator_guiding) {
            int_rot_dps_ = clampd(int_rot_dps_ - config.ki_rot * eff_rot * dt, -icap, icap);
        }

        const double tcap = config.max_trim_dps;
        const double raw_az  = clampd(-config.kp_az  * eff_az  + int_az_dps_,  -tcap, tcap);
        const double raw_alt = clampd(-config.kp_alt * eff_alt + int_alt_dps_, -tcap, tcap);
        const double raw_rot = config.enable_rotator_guiding
            ? clampd(-config.kp_rot * eff_rot + int_rot_dps_, -tcap, tcap)
            : 0.0;

        const double h = clampd(config.hysteresis, 0.0, 0.8);
        GuideVelocityTrim trim;
        trim.az_dps  = h * prev_trim_.az_dps  + (1.0 - h) * raw_az;
        trim.alt_dps = h * prev_trim_.alt_dps + (1.0 - h) * raw_alt;
        trim.rot_dps = h * prev_trim_.rot_dps + (1.0 - h) * raw_rot;
        prev_trim_ = trim;

        GuiderTelemetry tel;
        tel.state = state_;
        tel.locked_stars = pair_n;
        tel.reference_stars = ref_count_;
        tel.mean_snr = sum_snr / pair_n;
        tel.mean_hfr_px = sum_hfr / pair_n;
        tel.err_az_arcsec = err_az_arcsec;
        tel.err_alt_arcsec = err_alt_arcsec;
        tel.err_rot_deg = err_rot_deg;
        tel.rms_az_arcsec = calc_rms(hist_az_, hist_len_);
        tel.rms_alt_arcsec = calc_rms(hist_alt_, hist_len_);
        tel.rms_total_arcsec = hypot(tel.rms_az_arcsec, tel.rms_alt_arcsec);
        tel.rms_rot_deg = calc_rms(hist_rot_, hist_len_);
        tel.trim = trim;
        tel.frame_count = frame_count_;
        last_tel_ = tel;
        return tel;
    }

private:
    static inline double clampd(double v, double lo, double hi) {
        return (v < lo) ? lo : ((v > hi) ? hi : v);
    }

    static inline double apply_deadband(double v, double band) {
        if (fabs(v) <= band) return 0.0;
        return (v > 0.0) ? (v - band) : (v + band);
    }

    static inline void insertion_sort(double* a, int n) {
        for (int i = 1; i < n; ++i) {
            double key = a[i];
            int j = i - 1;
            while (j >= 0 && a[j] > key) {
                a[j + 1] = a[j];
                --j;
            }
            a[j + 1] = key;
        }
    }

    static inline double calc_rms(const double* buf, int n) {
        if (n <= 0) return 0.0;
        double s = 0.0;
        for (int i = 0; i < n; ++i) s += buf[i] * buf[i];
        return sqrt(s / static_cast<double>(n));
    }

    void reset_state() {
        state_ = GuiderState::Idle;
        ref_count_ = 0;
        int_az_dps_ = 0.0;
        int_alt_dps_ = 0.0;
        int_rot_dps_ = 0.0;
        prev_trim_ = GuideVelocityTrim{};
        hist_head_ = 0;
        hist_len_ = 0;
        frame_count_ = 0;
        last_tel_ = GuiderTelemetry{};
    }

    void push_rms_sample(double az, double alt, double rot) {
        hist_az_[hist_head_] = az;
        hist_alt_[hist_head_] = alt;
        hist_rot_[hist_head_] = rot;
        hist_head_ = (hist_head_ + 1) % kRmsWindowLen;
        if (hist_len_ < kRmsWindowLen) hist_len_++;
    }

    double frame_cx_ = 320.0;
    double frame_cy_ = 240.0;
    GuiderState state_ = GuiderState::Idle;
    GuideStar ref_stars_[kMaxGuideStars] = {};
    int ref_count_ = 0;
    double int_az_dps_ = 0.0;
    double int_alt_dps_ = 0.0;
    double int_rot_dps_ = 0.0;
    GuideVelocityTrim prev_trim_;
    double hist_az_[kRmsWindowLen] = {};
    double hist_alt_[kRmsWindowLen] = {};
    double hist_rot_[kRmsWindowLen] = {};
    int hist_head_ = 0;
    int hist_len_ = 0;
    uint32_t frame_count_ = 0;
    GuiderTelemetry last_tel_;
};

} // namespace stardrive
