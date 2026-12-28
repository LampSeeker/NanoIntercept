#pragma once

#include "vision_uart_protocol.hpp"

#include <cstddef>
#include <cstdint>

namespace grove_vision {

struct RawVisionBox {
    float cx = 0.0f;
    float cy = 0.0f;
    float w = 0.0f;
    float h = 0.0f;
    float score = 0.0f;
    std::uint16_t class_id = 0;
};

using UartWriteFn = int (*)(const std::uint8_t* data, std::size_t len, void* user_ctx);

class VisionTxBridge {
public:
    explicit VisionTxBridge(float conf_thres = 0.35f) noexcept
        : conf_thres_(conf_thres) {}

    void reset() noexcept { frame_id_ = 0; }

    [[nodiscard]] std::uint32_t frame_id() const noexcept { return frame_id_; }

    // Filters by conf_thres, keeps top kVisionMaxDetections by score, encodes and transmits.
    // Returns encoded byte count sent on success, or 0 on invalid callback / encode failure.
    [[nodiscard]] std::size_t send_frame(
        std::uint32_t timestamp_ms,
        const RawVisionBox* boxes,
        std::size_t count,
        UartWriteFn write_fn,
        void* user_ctx = nullptr
    ) noexcept {
        if (write_fn == nullptr || (count > 0 && boxes == nullptr)) {
            return 0;
        }

        guidance::core::DetectionWire top[guidance::core::kVisionMaxDetections]{};
        std::size_t top_n = 0;

        for (std::size_t i = 0; i < count; ++i) {
            const RawVisionBox& b = boxes[i];
            if (b.score < conf_thres_) {
                continue;
            }
            const guidance::core::DetectionWire wire{
                b.cx, b.cy, b.w, b.h, b.score, b.class_id
            };

            // Keep top[] sorted descending by score via insertion (max 16 elements).
            std::size_t pos = top_n;
            if (top_n < guidance::core::kVisionMaxDetections) {
                ++top_n;
            } else if (wire.score <= top[top_n - 1].score) {
                continue;
            } else {
                pos = top_n - 1;
            }

            while (pos > 0 && wire.score > top[pos - 1].score) {
                top[pos] = top[pos - 1];
                --pos;
            }
            top[pos] = wire;
        }

        std::uint8_t tx_buf[guidance::core::kVisionMaxPacketBytes]{};
        const std::size_t pkt_len = guidance::core::encode_detection_packet(
            frame_id_,
            timestamp_ms,
            top_n > 0 ? top : nullptr,
            top_n,
            tx_buf,
            sizeof(tx_buf)
        );
        if (pkt_len == 0) {
            return 0;
        }

        const int written = write_fn(tx_buf, pkt_len, user_ctx);
        ++frame_id_;
        return (written == static_cast<int>(pkt_len)) ? pkt_len : 0;
    }

private:
    float conf_thres_;
    std::uint32_t frame_id_ = 0;
};

} // namespace grove_vision
