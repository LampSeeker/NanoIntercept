#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "vision_tx_bridge.hpp"
#include "vision_uart_parser.hpp"

using namespace guidance::core;
using namespace grove_vision;

namespace {

struct CaptureBuf {
    std::array<std::uint8_t, 512> data{};
    std::size_t len = 0;
};

int capture_write(const std::uint8_t* data, std::size_t len, void* ctx) {
    auto* cap = static_cast<CaptureBuf*>(ctx);
    if (len > cap->data.size()) {
        return -1;
    }
    for (std::size_t i = 0; i < len; ++i) {
        cap->data[i] = data[i];
    }
    cap->len = len;
    return static_cast<int>(len);
}

bool near(float a, float b, float eps = 1e-6f) {
    return std::fabs(a - b) <= eps;
}

void test_tx_to_rx_roundtrip() {
    VisionTxBridge tx(0.35f);
    const std::array<RawVisionBox, 3> boxes{{
        {320.5f, 240.25f, 40.0f, 32.0f, 0.90f, 2},
        {10.0f, 20.0f, 5.0f, 5.0f, 0.20f, 9}, // Below conf_thres: dropped.
        {100.0f, 80.5f, 18.0f, 22.0f, 0.65f, 1}
    }};

    CaptureBuf cap{};
    const std::size_t sent = tx.send_frame(1234u, boxes.data(), boxes.size(), capture_write, &cap);
    assert(sent == cap.len);
    assert(sent == 2 + sizeof(DetectionPacketHeader) + 2 * sizeof(DetectionWire) + 2);
    assert(tx.frame_id() == 1u);

    VisionUartParser rx;
    ParsedDetectionFrame frame{};
    bool got = false;
    for (std::size_t i = 0; i < cap.len; ++i) {
        got |= rx.feed_byte(cap.data[i], frame);
    }
    assert(got);
    assert(frame.frame_id == 0u);
    assert(frame.timestamp_ms == 1234u);
    assert(frame.count == 2);
    assert(near(static_cast<float>(frame.detections[0].cx), 320.5f));
    assert(near(static_cast<float>(frame.detections[0].score), 0.90f));
    assert(frame.detections[0].class_id == 2);
    assert(near(static_cast<float>(frame.detections[1].score), 0.65f));
    assert(frame.detections[1].class_id == 1);
}

void test_tx_top16_clamp() {
    VisionTxBridge tx(0.1f);
    std::array<RawVisionBox, 20> boxes{};
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        boxes[i] = {static_cast<float>(i), 0.0f, 10.0f, 10.0f, 0.1f + 0.04f * static_cast<float>(i), static_cast<std::uint16_t>(i)};
    }

    CaptureBuf cap{};
    const std::size_t sent = tx.send_frame(2000u, boxes.data(), boxes.size(), capture_write, &cap);
    assert(sent == kVisionMaxPacketBytes);

    VisionUartParser rx;
    ParsedDetectionFrame frame{};
    bool got = false;
    for (std::size_t i = 0; i < cap.len; ++i) {
        got |= rx.feed_byte(cap.data[i], frame);
    }
    assert(got);
    assert(frame.count == kVisionMaxDetections);
    // Highest score (index 19) is first, lowest 4 (0..3) were dropped.
    assert(frame.detections[0].class_id == 19);
    assert(frame.detections[15].class_id == 4);
}

void test_tx_empty_heartbeat_frame() {
    VisionTxBridge tx(0.5f);
    const std::array<RawVisionBox, 1> boxes{{
        {0.0f, 0.0f, 10.0f, 10.0f, 0.1f, 0}
    }};

    CaptureBuf cap{};
    const std::size_t sent = tx.send_frame(3000u, boxes.data(), boxes.size(), capture_write, &cap);
    assert(sent == 13);

    VisionUartParser rx;
    ParsedDetectionFrame frame{};
    bool got = false;
    for (std::size_t i = 0; i < cap.len; ++i) {
        got |= rx.feed_byte(cap.data[i], frame);
    }
    assert(got);
    assert(frame.count == 0);
    assert(frame.timestamp_ms == 3000u);
}

void test_tx_null_callback_safe() {
    VisionTxBridge tx;
    assert(tx.send_frame(0u, nullptr, 0, nullptr, nullptr) == 0);
    assert(tx.frame_id() == 0u);
}

} // namespace

int main() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    Eigen::internal::set_is_malloc_allowed(false);
#endif
    test_tx_to_rx_roundtrip();
    test_tx_top16_clamp();
    test_tx_empty_heartbeat_frame();
    test_tx_null_callback_safe();
    std::printf("PASS vision_tx_bridge all\n");
    return 0;
}
