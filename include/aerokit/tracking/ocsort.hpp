#pragma once

#include "../core/types.hpp"

#include <cstddef>
#include <span>

namespace AeroKit::Tracking {
using ::guidance::core::Detection2DCore;
using ::guidance::core::TrackOutputCore;

class OCSORTCore final {
public:
    static constexpr std::size_t kStorageSize = (sizeof(Core::Real) > 4) ? 98304u : 49152u;
    static constexpr std::size_t kStorageAlign = 16u;

    explicit OCSORTCore(
        Core::Real iou_threshold = Core::Real(0.2),
        Core::Real lambda_ocm = Core::Real(0.2),
        int max_age = 30,
        int min_hits = 1
    ) noexcept;
    ~OCSORTCore() noexcept;

    OCSORTCore(const OCSORTCore&) = delete;
    OCSORTCore& operator=(const OCSORTCore&) = delete;
    OCSORTCore(OCSORTCore&&) = delete;
    OCSORTCore& operator=(OCSORTCore&&) = delete;

    void reset() noexcept;

    [[nodiscard]] std::size_t update(
        std::span<const Detection2DCore> detections,
        std::span<TrackOutputCore> out_tracks,
        const Core::Mat3r* affine_3x3 = nullptr
    ) noexcept;

    [[nodiscard]] std::size_t active_track_count() const noexcept;

private:
    alignas(kStorageAlign) std::byte storage_[kStorageSize]{};
};
} // namespace AeroKit::Tracking
