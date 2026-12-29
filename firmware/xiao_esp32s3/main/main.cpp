#include <cstdio>
#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include "precision.hpp"
#include "guidance_3d_core.hpp"
#include "inekf_core.hpp"
#include "ocsort_core.hpp"
#include "vision_uart_parser.hpp"
#include "vision_uart_protocol.hpp"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef CONFIG_IDF_TARGET_ESP32S3
#error This self-test requires the ESP32-S3 target.
#endif

// XIAO ESP32-S3 default UART1 pins for Grove Vision AI V2 (D0=GPIO1, D1=GPIO2).
// Chosen to avoid conflicting with UART_NUM_0 / USB Serial JTAG logs.
#ifndef VISION_UART_TX_PIN
#define VISION_UART_TX_PIN GPIO_NUM_1
#endif
#ifndef VISION_UART_RX_PIN
#define VISION_UART_RX_PIN GPIO_NUM_2
#endif
#ifndef VISION_UART_BAUD
#define VISION_UART_BAUD 921600
#endif

static constexpr int sum(std::span<const int> values) {
    int total = 0;
    for (int value : values) total += value;
    return total;
}

static void init_vision_uart() {
    uart_config_t cfg{};
    cfg.baud_rate = VISION_UART_BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, VISION_UART_TX_PIN, VISION_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 1024, 0, 0, nullptr, 0));
}

// Gravity-compensated inertial ownship acceleration state for FC / MAVLink integration.
struct OwnshipState {
    guidance::core::Vec3r world_accel = guidance::core::Vec3r::Zero(); // [m/s^2], gravity removed
    bool has_valid_imu = false;
    guidance::core::Real imu_age_sec = 0.0f;
};

struct PipelineRuntime {
    static constexpr guidance::core::Real kImuMaxAgeSec = 0.05f;
    static constexpr guidance::core::Real kImuLpfCutoffHz = 25.0f;
    static constexpr guidance::core::Real kImuLpfTau =
        1.0f / (2.0f * 3.14159265358979323846f * kImuLpfCutoffHz);

    guidance::core::OCSORTCore tracker;
    guidance::core::TargetInEKFCore ekf;
    guidance::core::GuidanceController3DCore ctrl;
    guidance::core::VisionUartParser parser;
    guidance::core::ParsedDetectionFrame rx_frame{};
    std::array<guidance::core::TrackOutputCore, guidance::core::kMaxTracks> out_tracks{};

    int locked_track_id = -1;
    std::uint32_t prev_timestamp_ms = 0;
    bool has_prev_ts = false;
    guidance::core::Vec3r prev_a_cmd = guidance::core::Vec3r::Zero();
    guidance::core::Vec3r est_a_m = guidance::core::Vec3r::Zero();
    guidance::core::Vec3r filtered_imu_accel = guidance::core::Vec3r::Zero();
    bool has_imu_lpf_state = false;
    OwnshipState ownship{};

    void reset() noexcept {
        tracker.reset();
        ekf.reset();
        parser.reset();
        // Sync effective lag tau_eff = tau_att (0.020 s) + tau_thrust (0.030 s) = 0.050 s for agile 6-DoF quad.
        guidance::core::OglSingerFovParams ogl_params = ctrl.ogl_params();
        ogl_params.autopilot_tau = 0.050f;
        ctrl.set_ogl_params(ogl_params);
        locked_track_id = -1;
        prev_timestamp_ms = 0;
        has_prev_ts = false;
        prev_a_cmd = guidance::core::Vec3r::Zero();
        est_a_m = guidance::core::Vec3r::Zero();
        filtered_imu_accel = guidance::core::Vec3r::Zero();
        has_imu_lpf_state = false;
        ownship = OwnshipState{};
    }

    guidance::core::Vec3r update_self_accel_feedback(guidance::core::Real dt) noexcept {
        using guidance::core::Real;
        const Real tau = ctrl.ogl_params().autopilot_tau;
        const Real alpha_obs = (tau > Real(1e-4)) ? (dt / (tau + dt)) : Real(1.0);
        // Always advance the 1st-order lag observer so IMU timeout fallback is bumpless.
        est_a_m += alpha_obs * (prev_a_cmd - est_a_m);

        if (ownship.has_valid_imu && ownship.imu_age_sec >= Real(0.0) && ownship.imu_age_sec <= kImuMaxAgeSec) {
            const Real alpha_lpf = dt / (kImuLpfTau + dt);
            if (!has_imu_lpf_state) {
                filtered_imu_accel = ownship.world_accel;
                has_imu_lpf_state = true;
            } else {
                filtered_imu_accel += alpha_lpf * (ownship.world_accel - filtered_imu_accel);
            }
            return filtered_imu_accel;
        }
        has_imu_lpf_state = false;
        return est_a_m;
    }

    int64_t process_frame(const guidance::core::ParsedDetectionFrame& frame) {
        using namespace guidance::core;
        const int64_t t0_us = esp_timer_get_time();

        Real dt = 0.05f;
        if (has_prev_ts && frame.timestamp_ms > prev_timestamp_ms) {
            const Real raw_dt = static_cast<Real>(frame.timestamp_ms - prev_timestamp_ms) * 0.001f;
            if (raw_dt < 0.005f) {
                dt = 0.005f;
            } else if (raw_dt > 0.2f) {
                dt = 0.2f;
            } else {
                dt = raw_dt;
            }
        }
        prev_timestamp_ms = frame.timestamp_ms;
        has_prev_ts = true;

        const std::span<const Detection2DCore> det_span(frame.detections.data(), frame.count);
        const std::size_t n_trk = tracker.update(det_span, out_tracks, nullptr);

        int sel_idx = -1;
        if (locked_track_id >= 0) {
            for (std::size_t i = 0; i < n_trk; ++i) {
                if (out_tracks[i].track_id == locked_track_id) {
                    sel_idx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (sel_idx < 0 && n_trk > 0) {
            Real best_score = -1.0f;
            for (std::size_t i = 0; i < n_trk; ++i) {
                if (out_tracks[i].score > best_score) {
                    best_score = out_tracks[i].score;
                    sel_idx = static_cast<int>(i);
                }
            }
            locked_track_id = out_tracks[sel_idx].track_id;
        } else if (n_trk == 0) {
            locked_track_id = -1;
        }

        Vec3r est_pos = Vec3r::Zero();
        Vec3r est_vel = Vec3r::Zero();
        PursuitResult pr{};
        GuidanceStatus st = GuidanceStatus::Ok;

        if (sel_idx >= 0) {
            const auto& tgt = out_tracks[sel_idx];
            ekf.update(Vec2r(tgt.cx, tgt.cy), tgt.w,
                       Vec3r::Zero(), Mat3r::Identity(), dt, 0.035f,
                       nullptr, 0.0f, nullptr, est_pos, est_vel);
            const Vec3r self_accel = update_self_accel_feedback(dt);
            st = ctrl.compute_pursuit_accel(
                Vec3r::Zero(), Vec3r(10.0f, 0.0f, 0.0f), est_pos, est_vel,
                nullptr, GuidanceMode::OglSingerFov, pr, &self_accel, nullptr);
            if (st == GuidanceStatus::Ok) {
                prev_a_cmd = pr.a_cmd;
            }
        }

        const int64_t elapsed_us = esp_timer_get_time() - t0_us;
        std::printf("vision frame=%u tracks=%zu lock=%d status=%u dt=%.3f pos=(%.2f,%.2f,%.2f) a_cmd=(%.2f,%.2f,%.2f) elapsed_us=%lld\n",
                    static_cast<unsigned>(frame.frame_id), n_trk, locked_track_id,
                    static_cast<unsigned>(st), dt,
                    est_pos.x(), est_pos.y(), est_pos.z(),
                    pr.a_cmd.x(), pr.a_cmd.y(), pr.a_cmd.z(),
                    static_cast<long long>(elapsed_us));
        return elapsed_us;
    }
};

static void run_loopback_smoke(PipelineRuntime& rt) {
    using namespace guidance::core;
    const std::array<DetectionWire, 1> dets{{
        {330.0f, 240.0f, 15.0f, 15.0f, 0.9f, 0}
    }};
    std::array<std::uint8_t, kVisionMaxPacketBytes> tx_buf{};
    const std::size_t pkt_len = encode_detection_packet(1u, 1000u, dets.data(), dets.size(), tx_buf.data(), tx_buf.size());

    bool parsed = false;
    for (std::size_t i = 0; i < pkt_len; ++i) {
        if (rt.parser.feed_byte(tx_buf[i], rt.rx_frame)) {
            parsed = true;
            (void)rt.process_frame(rt.rx_frame);
        }
    }
    std::printf("guidance_core sizes OCSORT=%zu InEKF=%zu Ctrl=%zu Parser=%zu\n",
                sizeof(OCSORTCore), sizeof(TargetInEKFCore), sizeof(GuidanceController3DCore),
                sizeof(VisionUartParser));
    std::printf("guidance_core loopback parsed=%d crc_err=%u len_err=%u\n",
                parsed ? 1 : 0,
                static_cast<unsigned>(rt.parser.crc_errors()),
                static_cast<unsigned>(rt.parser.length_errors()));
}

static void board_and_vision_loop(PipelineRuntime& rt) {
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0));
    init_vision_uart();
    std::printf("VISION UART1 ready | TX=GPIO%d RX=GPIO%d baud=%d\n",
                static_cast<int>(VISION_UART_TX_PIN),
                static_cast<int>(VISION_UART_RX_PIN),
                VISION_UART_BAUD);
    std::puts("LAB READY");
    std::fflush(stdout);

    char line[16]{};
    std::size_t length = 0;
    bool overflow = false;
    std::uint8_t rx_chunk[128]{};

    while (true) {
        // 1. Poll Grove Vision AI V2 binary stream on UART1.
        const int n_vis = uart_read_bytes(UART_NUM_1, rx_chunk, sizeof(rx_chunk), 0);
        for (int i = 0; i < n_vis; ++i) {
            if (rt.parser.feed_byte(rx_chunk[i], rt.rx_frame)) {
                (void)rt.process_frame(rt.rx_frame);
                std::fflush(stdout);
            }
        }

        // 2. Poll lab control commands on UART0 without blocking UART1.
        char byte = 0;
        while (uart_read_bytes(UART_NUM_0, &byte, 1, 0) == 1) {
            if (byte == '\n') {
                line[length] = '\0';
                const char* state = "ERROR";
                if (!overflow && std::strlen(line) == length) {
                    if (std::strcmp(line, "SEA") == 0) state = "SEA";
                    if (std::strcmp(line, "DECK") == 0) state = "DECK";
                    if (std::strcmp(line, "NONE") == 0) state = "NONE";
                }
                std::printf("LAB %s\n", state);
                std::fflush(stdout);
                length = 0;
                overflow = false;
            } else if (length < sizeof(line) - 1) {
                line[length++] = byte;
            } else {
                overflow = true;
            }
        }

        constexpr TickType_t poll_delay = pdMS_TO_TICKS(5);
        vTaskDelay(poll_delay > 0 ? poll_delay : 1);
    }
}

extern "C" void app_main() {
    Eigen::internal::set_is_malloc_allowed(false);
    constexpr std::array values{8, 5, 3};
    static_assert(sum(values) == 16);
    std::printf("XIAO self-test | ESP32-S3 | IDF %s | sum=%d\n",
                esp_get_idf_version(), sum(values));

    // Construct after app_main() starts so FreeRTOS FPU context is active on ESP32-S3.
    static PipelineRuntime rt;
    rt.reset();

    const auto core_stack_before = uxTaskGetStackHighWaterMark(nullptr);
    run_loopback_smoke(rt);
    const auto core_stack_after = uxTaskGetStackHighWaterMark(nullptr);
    std::printf("guidance_core_stack before_B=%u after_B=%u\n",
                static_cast<unsigned>(core_stack_before),
                static_cast<unsigned>(core_stack_after));

    const auto precision_stack_before = uxTaskGetStackHighWaterMark(nullptr);
    precision::run();
    const auto precision_stack_after = uxTaskGetStackHighWaterMark(nullptr);
    std::printf("precision_stack before_B=%u after_B=%u\n",
                static_cast<unsigned>(precision_stack_before),
                static_cast<unsigned>(precision_stack_after));

    constexpr auto caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    for (unsigned i = 0; i < 5; ++i) {
        multi_heap_info_t info{};
        heap_caps_get_info(&info, caps);
        std::printf("sample=%u internal_free_B=%zu min_free_B=%zu largest_B=%zu stack_margin_B=%u\n",
                    i + 1, info.total_free_bytes, info.minimum_free_bytes,
                    info.largest_free_block,
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    std::puts("XIAO self-test complete");
    std::fflush(stdout);
    board_and_vision_loop(rt);
}
