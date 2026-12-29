#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "vision_uart_parser.hpp"
#include "vision_uart_protocol.hpp"

using namespace guidance::core;

namespace {

bool near(float a, float b, float eps = 1e-6f) {
    return std::fabs(a - b) <= eps;
}

void test_valid_packet_roundtrip() {
    const std::array<DetectionWire, 2> dets{{
        {320.5f, 240.25f, 40.0f, 32.0f, 0.91f, 3},
        {100.0f, 80.5f, 18.0f, 22.0f, 0.65f, 1}
    }};
    std::array<std::uint8_t, kVisionMaxPacketBytes> buf{};
    const std::size_t n = encode_detection_packet(42u, 123456u, dets.data(), dets.size(), buf.data(), buf.size());
    assert(n == 2 + sizeof(DetectionPacketHeader) + 2 * sizeof(DetectionWire) + 2);

    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    bool got_frame = false;
    for (std::size_t i = 0; i < n; ++i) {
        if (parser.feed_byte(buf[i], frame)) {
            assert(i == n - 1);
            got_frame = true;
        }
    }
    assert(got_frame);
    assert(parser.crc_errors() == 0);
    assert(parser.length_errors() == 0);
    assert(frame.frame_id == 42u);
    assert(frame.timestamp_ms == 123456u);
    assert(frame.count == 2);
    assert(near(static_cast<float>(frame.detections[0].cx), 320.5f));
    assert(near(static_cast<float>(frame.detections[0].cy), 240.25f));
    assert(near(static_cast<float>(frame.detections[0].w), 40.0f));
    assert(near(static_cast<float>(frame.detections[0].h), 32.0f));
    assert(near(static_cast<float>(frame.detections[0].score), 0.91f));
    assert(frame.detections[0].class_id == 3);
    assert(frame.detections[1].class_id == 1);
}

void test_zero_detection_packet() {
    std::array<std::uint8_t, kVisionMaxPacketBytes> buf{};
    const std::size_t n = encode_detection_packet(7u, 99u, nullptr, 0, buf.data(), buf.size());
    assert(n == 13);

    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    bool got_frame = false;
    for (std::size_t i = 0; i < n; ++i) {
        got_frame |= parser.feed_byte(buf[i], frame);
    }
    assert(got_frame);
    assert(frame.frame_id == 7u);
    assert(frame.timestamp_ms == 99u);
    assert(frame.count == 0);
}

void test_fragmented_byte_by_byte_stream() {
    const std::array<DetectionWire, 1> dets{{
        {50.0f, 60.0f, 10.0f, 12.0f, 0.8f, 0}
    }};
    std::array<std::uint8_t, kVisionMaxPacketBytes> buf{};
    const std::size_t n = encode_detection_packet(9u, 500u, dets.data(), dets.size(), buf.data(), buf.size());

    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    // Feed in uneven chunks simulating UART RX fragmentation.
    std::size_t idx = 0;
    while (idx < n - 1) {
        assert(!parser.feed_byte(buf[idx++], frame));
    }
    assert(parser.feed_byte(buf[idx], frame));
    assert(frame.frame_id == 9u);
    assert(frame.count == 1);
}

void test_noise_and_repeated_magic_resync() {
    const std::array<DetectionWire, 1> dets{{
        {10.0f, 20.0f, 5.0f, 6.0f, 0.77f, 2}
    }};
    std::array<std::uint8_t, kVisionMaxPacketBytes> pkt{};
    const std::size_t n = encode_detection_packet(100u, 200u, dets.data(), dets.size(), pkt.data(), pkt.size());

    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    const std::array<std::uint8_t, 5> noise{0x12, 0xFF, 0xAA, 0x11, 0xAA};
    for (std::uint8_t b : noise) {
        assert(!parser.feed_byte(b, frame));
    }
    bool got_frame = false;
    for (std::size_t i = 0; i < n; ++i) {
        got_frame |= parser.feed_byte(pkt[i], frame);
    }
    assert(got_frame);
    assert(frame.frame_id == 100u);
    assert(frame.detections[0].class_id == 2);
}

void test_crc_mismatch_rejected() {
    const std::array<DetectionWire, 1> dets{{
        {10.0f, 20.0f, 5.0f, 6.0f, 0.5f, 0}
    }};
    std::array<std::uint8_t, kVisionMaxPacketBytes> bad{};
    const std::size_t n = encode_detection_packet(1u, 2u, dets.data(), dets.size(), bad.data(), bad.size());
    std::array<std::uint8_t, kVisionMaxPacketBytes> good = bad;
    bad[12] ^= 0x01; // Flip 1 payload bit.

    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    for (std::size_t i = 0; i < n; ++i) {
        assert(!parser.feed_byte(bad[i], frame));
    }
    assert(parser.crc_errors() == 1);

    bool got_frame = false;
    for (std::size_t i = 0; i < n; ++i) {
        got_frame |= parser.feed_byte(good[i], frame);
    }
    assert(got_frame);
    assert(frame.frame_id == 1u);
}

void test_invalid_num_detections_rejected() {
    std::array<std::uint8_t, 11> bad_hdr{
        kVisionMagic0, kVisionMagic1,
        0x01, 0x00, 0x00, 0x00, // frame_id
        0x02, 0x00, 0x00, 0x00, // timestamp_ms
        static_cast<std::uint8_t>(kVisionMaxDetections + 1)
    };
    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    for (std::uint8_t b : bad_hdr) {
        assert(!parser.feed_byte(b, frame));
    }
    assert(parser.length_errors() == 1);

    std::array<std::uint8_t, kVisionMaxPacketBytes> good{};
    const std::size_t n = encode_detection_packet(55u, 66u, nullptr, 0, good.data(), good.size());
    bool got_frame = false;
    for (std::size_t i = 0; i < n; ++i) {
        got_frame |= parser.feed_byte(good[i], frame);
    }
    assert(got_frame);
    assert(frame.frame_id == 55u);
}

void test_back_to_back_packets() {
    std::array<std::uint8_t, kVisionMaxPacketBytes * 2> stream{};
    const std::size_t n1 = encode_detection_packet(1u, 10u, nullptr, 0, stream.data(), stream.size());
    const std::size_t n2 = encode_detection_packet(2u, 20u, nullptr, 0, stream.data() + n1, stream.size() - n1);

    VisionUartParser parser;
    ParsedDetectionFrame frame{};
    int count = 0;
    std::uint32_t ids[2]{};
    for (std::size_t i = 0; i < n1 + n2; ++i) {
        if (parser.feed_byte(stream[i], frame)) {
            assert(count < 2);
            ids[count++] = frame.frame_id;
        }
    }
    assert(count == 2);
    assert(ids[0] == 1u && ids[1] == 2u);
}

void test_encoder_bounds_check() {
    std::array<std::uint8_t, 8> tiny{};
    assert(encode_detection_packet(0, 0, nullptr, 0, tiny.data(), tiny.size()) == 0);
    assert(encode_detection_packet(0, 0, nullptr, kVisionMaxDetections + 1, tiny.data(), 512) == 0);
    assert(encode_detection_packet(0, 0, nullptr, 1, tiny.data(), 512) == 0);
}

} // namespace

int main() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    Eigen::internal::set_is_malloc_allowed(false);
#endif
    test_valid_packet_roundtrip();
    test_zero_detection_packet();
    test_fragmented_byte_by_byte_stream();
    test_noise_and_repeated_magic_resync();
    test_crc_mismatch_rejected();
    test_invalid_num_detections_rejected();
    test_back_to_back_packets();
    test_encoder_bounds_check();
    std::printf("PASS vision_uart_parser all\n");
    return 0;
}
