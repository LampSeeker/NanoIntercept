#pragma once

#include "../core/types.hpp"
#include "uart_protocol.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace guidance::core {

static_assert(kVisionMaxDetections == kMaxDetections, "Wire max detections must match core pool");

struct ParsedDetectionFrame {
    std::uint32_t frame_id = 0;
    std::uint32_t timestamp_ms = 0;
    std::size_t count = 0;
    std::array<Detection2DCore, kMaxDetections> detections{};
};

class VisionUartParser {
public:
    void reset() noexcept;

    [[nodiscard]] bool feed_byte(std::uint8_t byte, ParsedDetectionFrame& out) noexcept;

    [[nodiscard]] std::uint32_t crc_errors() const noexcept { return crc_errors_; }
    [[nodiscard]] std::uint32_t length_errors() const noexcept { return length_errors_; }

private:
    enum class State : std::uint8_t {
        Sync0 = 0,
        Sync1,
        Header,
        Payload,
        Crc0,
        Crc1
    };

    static constexpr std::size_t kBodyCap =
        sizeof(DetectionPacketHeader) + kVisionMaxDetections * sizeof(DetectionWire);

    State state_ = State::Sync0;
    std::array<std::uint8_t, kBodyCap> body_{};
    std::size_t pos_ = 0;
    std::size_t payload_len_ = 0;
    std::uint8_t crc_lo_ = 0;
    std::uint32_t crc_errors_ = 0;
    std::uint32_t length_errors_ = 0;
};

} // namespace guidance::core

namespace AeroKit::Comm {
using ::guidance::core::VisionUartParser;
using ::guidance::core::ParsedDetectionFrame;
} // namespace AeroKit::Comm
