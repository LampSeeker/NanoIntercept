#include "vision_uart_parser.hpp"

#include <cstring>

namespace guidance::core {

void VisionUartParser::reset() noexcept {
    state_ = State::Sync0;
    pos_ = 0;
    payload_len_ = 0;
    crc_lo_ = 0;
}

bool VisionUartParser::feed_byte(std::uint8_t byte, ParsedDetectionFrame& out) noexcept {
    switch (state_) {
    case State::Sync0:
        if (byte == kVisionMagic0) {
            state_ = State::Sync1;
        }
        return false;

    case State::Sync1:
        if (byte == kVisionMagic1) {
            pos_ = 0;
            state_ = State::Header;
        } else if (byte != kVisionMagic0) {
            state_ = State::Sync0;
        }
        return false;

    case State::Header:
        body_[pos_++] = byte;
        if (pos_ == sizeof(DetectionPacketHeader)) {
            DetectionPacketHeader hdr{};
            std::memcpy(&hdr, body_.data(), sizeof(hdr));
            if (hdr.num_detections > kVisionMaxDetections) {
                ++length_errors_;
                reset();
                return false;
            }
            payload_len_ = static_cast<std::size_t>(hdr.num_detections) * sizeof(DetectionWire);
            state_ = (payload_len_ == 0) ? State::Crc0 : State::Payload;
        }
        return false;

    case State::Payload:
        body_[pos_++] = byte;
        if (pos_ == sizeof(DetectionPacketHeader) + payload_len_) {
            state_ = State::Crc0;
        }
        return false;

    case State::Crc0:
        crc_lo_ = byte;
        state_ = State::Crc1;
        return false;

    case State::Crc1: {
        const std::uint16_t rx_crc =
            static_cast<std::uint16_t>(crc_lo_) | (static_cast<std::uint16_t>(byte) << 8);
        const std::uint16_t calc_crc = crc16_ccitt(body_.data(), sizeof(DetectionPacketHeader) + payload_len_);

        if (rx_crc != calc_crc) {
            ++crc_errors_;
            reset();
            return false;
        }

        DetectionPacketHeader hdr{};
        std::memcpy(&hdr, body_.data(), sizeof(hdr));
        out.frame_id = hdr.frame_id;
        out.timestamp_ms = hdr.timestamp_ms;
        out.count = hdr.num_detections;

        const std::uint8_t* ptr = body_.data() + sizeof(hdr);
        for (std::size_t i = 0; i < out.count; ++i) {
            DetectionWire w{};
            std::memcpy(&w, ptr + i * sizeof(DetectionWire), sizeof(w));
            out.detections[i] = {
                static_cast<Real>(w.x),
                static_cast<Real>(w.y),
                static_cast<Real>(w.w),
                static_cast<Real>(w.h),
                static_cast<Real>(w.score),
                static_cast<int>(w.class_id)
            };
        }

        reset();
        return true;
    }
    }
    reset();
    return false;
}

} // namespace guidance::core
