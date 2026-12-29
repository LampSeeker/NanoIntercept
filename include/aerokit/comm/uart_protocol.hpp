#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace guidance::core {

inline constexpr std::uint8_t kVisionMagic0 = 0xAA;
inline constexpr std::uint8_t kVisionMagic1 = 0x55;
inline constexpr std::size_t kVisionMaxDetections = 16;

#pragma pack(push, 1)
struct DetectionWire {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;
    float score = 0.0f;
    std::uint16_t class_id = 0;
};

struct DetectionPacketHeader {
    std::uint32_t frame_id = 0;
    std::uint32_t timestamp_ms = 0;
    std::uint8_t num_detections = 0;
};
#pragma pack(pop)

static_assert(sizeof(DetectionWire) == 22, "DetectionWire must be 22 bytes packed");
static_assert(sizeof(DetectionPacketHeader) == 9, "DetectionPacketHeader must be 9 bytes packed");

inline constexpr std::size_t kVisionMaxPacketBytes =
    2 + sizeof(DetectionPacketHeader) + kVisionMaxDetections * sizeof(DetectionWire) + 2;

[[nodiscard]] inline std::uint16_t crc16_ccitt(
    const std::uint8_t* data,
    std::size_t len,
    std::uint16_t init = 0xFFFFu
) noexcept {
    std::uint16_t crc = init;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<std::uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

[[nodiscard]] inline std::size_t encode_detection_packet(
    std::uint32_t frame_id,
    std::uint32_t timestamp_ms,
    const DetectionWire* dets,
    std::size_t count,
    std::uint8_t* out_buf,
    std::size_t out_cap
) noexcept {
    if (out_buf == nullptr || count > kVisionMaxDetections || (count > 0 && dets == nullptr)) {
        return 0;
    }
    const std::size_t payload_len = count * sizeof(DetectionWire);
    const std::size_t total_len = 2 + sizeof(DetectionPacketHeader) + payload_len + 2;
    if (out_cap < total_len) {
        return 0;
    }

    out_buf[0] = kVisionMagic0;
    out_buf[1] = kVisionMagic1;

    DetectionPacketHeader hdr{};
    hdr.frame_id = frame_id;
    hdr.timestamp_ms = timestamp_ms;
    hdr.num_detections = static_cast<std::uint8_t>(count);
    std::memcpy(out_buf + 2, &hdr, sizeof(hdr));

    if (count > 0) {
        std::memcpy(out_buf + 2 + sizeof(hdr), dets, payload_len);
    }

    const std::uint16_t crc = crc16_ccitt(out_buf + 2, sizeof(hdr) + payload_len);
    std::memcpy(out_buf + 2 + sizeof(hdr) + payload_len, &crc, sizeof(crc));
    return total_len;
}

} // namespace guidance::core

namespace AeroKit::Comm {
using ::guidance::core::DetectionWire;
using ::guidance::core::DetectionPacketHeader;
using ::guidance::core::kVisionMaxPacketBytes;
using ::guidance::core::kVisionMaxDetections;
using ::guidance::core::crc16_ccitt;
} // namespace AeroKit::Comm
