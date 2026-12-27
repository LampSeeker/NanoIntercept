#include <cstdio>
#include <array>
#include <span>
#include "precision.hpp"
#include "guidance_3d_core.hpp"
#include "inekf_core.hpp"
#include "ocsort_core.hpp"
#include <cstring>
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef CONFIG_IDF_TARGET_ESP32S3
#error This self-test requires the ESP32-S3 target.
#endif

static constexpr int sum(std::span<const int> values) {
    int total = 0;
    for (int value : values) total += value;
    return total;
}

static void board_link() {
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0));
    std::puts("LAB READY");
    std::fflush(stdout);
    char line[16]{};
    std::size_t length = 0;
    bool overflow = false;
    char byte;
    while (true) {
        if (uart_read_bytes(UART_NUM_0, &byte, 1, portMAX_DELAY) != 1) continue;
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
}

static void guidance_core_smoke() {
    using namespace guidance::core;
    // Construct after app_main() starts so FreeRTOS FPU context is active on ESP32-S3.
    static OCSORTCore tracker;
    static TargetInEKFCore ekf;
    static GuidanceController3DCore ctrl;
    tracker.reset();
    ekf.reset();

    const std::array<Detection2DCore, 1> dets{{
        {330.0f, 240.0f, 15.0f, 15.0f, 0.9f, 0}
    }};
    std::array<TrackOutputCore, kMaxTracks> out_tracks{};
    const std::size_t n_trk = tracker.update(dets, out_tracks, nullptr);

    Vec3r est_pos = Vec3r::Zero();
    Vec3r est_vel = Vec3r::Zero();
    if (n_trk > 0) {
        ekf.update(Vec2r(out_tracks[0].cx, out_tracks[0].cy), out_tracks[0].w,
                   Vec3r::Zero(), Mat3r::Identity(), 0.05f, 0.035f,
                   nullptr, 0.0f, nullptr, est_pos, est_vel);
    }

    PursuitResult pr{};
    const auto st = ctrl.compute_pursuit_accel(
        Vec3r::Zero(), Vec3r(10.0f, 0.0f, 0.0f), est_pos, est_vel,
        nullptr, GuidanceMode::VectorPNG, pr);

    std::printf("guidance_core sizes OCSORT=%zu InEKF=%zu Ctrl=%zu\n",
                sizeof(OCSORTCore), sizeof(TargetInEKFCore), sizeof(GuidanceController3DCore));
    std::printf("guidance_core smoke tracks=%zu status=%u pos=(%.2f,%.2f,%.2f) a_cmd=(%.2f,%.2f,%.2f)\n",
                n_trk, static_cast<unsigned>(st),
                est_pos.x(), est_pos.y(), est_pos.z(),
                pr.a_cmd.x(), pr.a_cmd.y(), pr.a_cmd.z());
}

extern "C" void app_main() {
    constexpr std::array values{8, 5, 3};
    static_assert(sum(values) == 16);
    std::printf("XIAO self-test | ESP32-S3 | IDF %s | sum=%d\n",
                esp_get_idf_version(), sum(values));
    const auto core_stack_before = uxTaskGetStackHighWaterMark(nullptr);
    guidance_core_smoke();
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
    board_link();
}
