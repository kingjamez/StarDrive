// Native C++17 verification suite for the ESP32-P4 Zero-Heap Autoguider Core.
// Compile & run on macOS/Linux without ESP32-P4 hardware:
//   clang++ -std=c++17 -O2 -Wall -Wextra -I../../src -I../include test_guider_core.cpp -o /tmp/test_p4_guider && /tmp/test_p4_guider

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include "stardrive_guider_core.h"

using namespace stardrive;

struct SimStar {
    double x, y, amp;
};

static std::vector<uint8_t> render_frame(
    int w,
    int h,
    const std::vector<SimStar>& stars,
    const std::vector<std::pair<int, int>>& hot_pixels
) {
    std::vector<uint8_t> img(static_cast<size_t>(w * h), 14);
    const double sigma = 1.6;
    const double inv2s2 = 1.0 / (2.0 * sigma * sigma);
    for (const auto& s : stars) {
        int x0 = std::max(0, static_cast<int>(floor(s.x)) - 6);
        int x1 = std::min(w - 1, static_cast<int>(ceil(s.x)) + 6);
        int y0 = std::max(0, static_cast<int>(floor(s.y)) - 6);
        int y1 = std::min(h - 1, static_cast<int>(ceil(s.y)) + 6);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const double dx = x - s.x;
                const double dy = y - s.y;
                const double v = s.amp * exp(-(dx * dx + dy * dy) * inv2s2);
                const double cur = img[static_cast<size_t>(y * w + x)] + v;
                img[static_cast<size_t>(y * w + x)] = static_cast<uint8_t>(std::min(255.0, round(cur)));
            }
        }
    }
    for (const auto& hp : hot_pixels) {
        if (hp.first >= 0 && hp.first < w && hp.second >= 0 && hp.second < h) {
            img[static_cast<size_t>(hp.second * w + hp.first)] = 240;
        }
    }
    return img;
}

static void assert_true(bool cond, const char* msg) {
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        exit(1);
    }
}

int main() {
    printf("=== StarDrive ESP32-P4 Zero-Heap C++17 Autoguider Core Tests ===\n");
    printf("Static SRAM footprint of StarDriveGuiderCore: %zu bytes\n", sizeof(StarDriveGuiderCore));
    assert_true(sizeof(StarDriveGuiderCore) < 4096, "StarDriveGuiderCore must fit cleanly under 4 KB SRAM!");

    // 1. Sub-pixel centroid accuracy + 100% hot-pixel rejection
    {
        const int w = 240, h = 180;
        const std::vector<SimStar> truth = {
            {62.37, 54.82, 180.0},
            {145.63, 71.24, 150.0},
            {98.15, 132.48, 120.0},
            {184.91, 122.11, 140.0},
        };
        auto img = render_frame(w, h, truth, {{40, 40}, {110, 90}, {190, 50}});
        GuideStar det[kMaxGuideStars];
        int n = StarDriveGuiderCore::detect_stars_u8(img.data(), w, h, StarDetectConfig{}, det, kMaxGuideStars);
        assert_true(n == 4, "Expected exactly 4 real stars and 0 hot pixels");
        double max_err = 0.0;
        for (const auto& t : truth) {
            double best = 1e9;
            for (int i = 0; i < n; ++i) {
                best = std::min(best, hypot(det[i].x - t.x, det[i].y - t.y));
            }
            max_err = std::max(max_err, best);
        }
        printf("[1/3] Sub-pixel centroid + hot-pixel test: 4/4 stars, max error = %.4f px (< 0.06 px) OK\n", max_err);
        assert_true(max_err < 0.06, "Centroid error exceeded 0.06 px");
    }

    // 2. 37-deg rotated mirrored OAG Jacobian calibration + 30s closed-loop guiding + Axis 2 derotator
    {
        const int w = 320, h = 240;
        const double px_per_deg = 1800.0; // 2.0"/px
        const double cam_rot = 37.0 * kPi / 180.0;
        const double parity = -1.0; // Mirrored OAG prism

        auto mount_to_px = [&](double d_az, double d_alt, double& ox, double& oy) {
            const double u = d_az * px_per_deg;
            const double v = parity * d_alt * px_per_deg;
            ox = u * cos(cam_rot) - v * sin(cam_rot);
            oy = u * sin(cam_rot) + v * cos(cam_rot);
        };

        double az_x, az_y, alt_x, alt_y;
        mount_to_px(0.02, 0.0, az_x, az_y);
        mount_to_px(0.0, 0.02, alt_x, alt_y);

        GuideCameraCalibration cal;
        assert_true(calibrate_guide_camera(0.02, az_x, az_y, 0.02, alt_x, alt_y, cal), "Calibration failed");
        assert_true(fabs(cal.arcsec_per_px - 2.0) < 0.02, "Plate scale mismatch");
        assert_true(cal.mirrored_parity, "Mirrored OAG parity not detected");
        assert_true(fabs(cal.orthogonality_deg - 90.0) < 0.2, "Orthogonality mismatch");

        StarDriveGuiderCore guider;
        guider.configure(GuiderConfig{}, cal, w, h);

        const std::vector<SimStar> base_stars = {
            {80.0, 65.0, 170.0},
            {235.0, 72.0, 155.0},
            {165.0, 118.0, 190.0},
            {92.0, 178.0, 145.0},
            {228.0, 185.0, 160.0},
            {150.0, 52.0, 130.0},
        };
        auto init_img = render_frame(w, h, base_stars, {{40, 40}, {275, 190}});
        assert_true(guider.lock_from_frame_u8(init_img.data(), w, h) == 6, "Expected 6 locked stars");

        // Closed-loop 30s simulation with 20" p-p periodic gear error + unmodeled drift on Az/Alt/Rot
        double mount_az_err_deg = 0.0;
        double mount_alt_err_deg = 0.0;
        double mount_rot_err_deg = 0.0;
        const double dt = 0.5;
        GuiderTelemetry last_tel;

        for (int step = 0; step < 60; ++step) {
            const double t = step * dt;
            const double pe_az = (10.0 / 3600.0) * sin(t * 0.10); // +/- 10" (20" p-p) PE
            const double tot_az = mount_az_err_deg + pe_az;
            const double tot_alt = mount_alt_err_deg;

            double dx_px, dy_px;
            mount_to_px(tot_az, tot_alt, dx_px, dy_px);
            const double theta = (parity * mount_rot_err_deg) * kPi / 180.0;
            const double fcx = w * 0.5, fcy = h * 0.5;

            std::vector<SimStar> shifted;
            shifted.reserve(base_stars.size());
            for (const auto& s : base_stars) {
                const double ox = s.x - fcx;
                const double oy = s.y - fcy;
                shifted.push_back({
                    fcx + ox * cos(theta) - oy * sin(theta) + dx_px,
                    fcy + ox * sin(theta) + oy * cos(theta) + dy_px,
                    s.amp
                });
            }
            auto frame = render_frame(w, h, shifted, {{40, 40}});
            last_tel = guider.process_frame_u8(frame.data(), w, h, dt);

            // Integrate physical plant: unmodeled gear drift + guider velocity trim!
            mount_az_err_deg  += (0.00035 + last_tel.trim.az_dps)  * dt;
            mount_alt_err_deg += (-0.00025 + last_tel.trim.alt_dps) * dt;
            mount_rot_err_deg += (-0.0080 + last_tel.trim.rot_dps) * dt;
        }

        printf("[2/3] 30s closed-loop OAG guiding + derotator: RMS = %.2f\" (Az %.2f\", Alt %.2f\") | rot_err = %+.3f deg OK\n",
               last_tel.rms_total_arcsec, last_tel.rms_az_arcsec, last_tel.rms_alt_arcsec, mount_rot_err_deg);
        assert_true(last_tel.state == GuiderState::LockedGuiding, "Must stay locked");
        assert_true(last_tel.locked_stars == 6, "Must track all 6 stars");
        assert_true(last_tel.rms_total_arcsec < 1.2, "Guiding RMS too high");
        assert_true(fabs(mount_rot_err_deg) < 0.05, "Field derotator error too high");
    }

    // 3. Bit-exact StarDrive COBS+CRC16 CMD_SET_VELOCITY UART packet verification
    {
        MountVelocityScale scale;
        scale.az_steps_per_deg = 3180.0;
        scale.alt_steps_per_deg = 2640.0;
        scale.rot_steps_per_deg = 800.0;
        scale.az_polarity = 1.0;
        scale.alt_polarity = -1.0;
        scale.rot_polarity = 1.0;

        GuideVelocityTrim trim;
        trim.az_dps = 0.001;
        trim.alt_dps = -0.0005;
        trim.rot_dps = 0.002;

        uint8_t wire[48] = {};
        const size_t n = build_set_velocity_frame(
            42, WD_STRICT_FAST, scale, 0.004, 0.002, 0.005, trim, wire
        );
        assert_true(n > 20 && wire[n - 1] == 0x00, "COBS frame must end with 0x00 delimiter");

        uint8_t decoded[64] = {};
        const int plen = sd_deframe_packet(wire, n, decoded, sizeof(decoded));
        assert_true(plen == 20, "CMD_SET_VELOCITY payload must be exactly 20 bytes");
        assert_true(decoded[0] == SD_PROTO_VERSION && decoded[1] == 42 && decoded[2] == CMD_SET_VELOCITY, "Header mismatch");
        assert_true(decoded[3] == WD_STRICT_FAST, "Watchdog mode mismatch");

        const double dec_az  = static_cast<double>(sd_read_i32(decoded + 4))  / kQ16One;
        const double dec_alt = static_cast<double>(sd_read_i32(decoded + 8))  / kQ16One;
        const double dec_rot = static_cast<double>(sd_read_i32(decoded + 12)) / kQ16One;
        assert_true(fabs(dec_az  - (0.005 * 3180.0)) < 0.01, "Az Q16.16 sps mismatch");
        assert_true(fabs(dec_alt - (-0.0015 * 2640.0)) < 0.01, "Alt Q16.16 sps mismatch");
        assert_true(fabs(dec_rot - (0.007 * 800.0)) < 0.01, "Rot Q16.16 sps mismatch");
        printf("[3/3] Binary COBS+CRC16 CMD_SET_VELOCITY wire frame (%zu bytes): Az=%.2f Alt=%.2f Rot=%.2f sps OK\n",
               n, dec_az, dec_alt, dec_rot);
    }

    printf("=== ALL ESP32-P4 AUTOGUIDER TESTS PASSED ===\n");
    return 0;
}
