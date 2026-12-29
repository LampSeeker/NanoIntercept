#pragma once

#include "../core/types.hpp"

#include <cstddef>

namespace AeroKit::Estimation {

class TargetInEKFCore final {
public:
    static constexpr std::size_t kStorageSize = (sizeof(Core::Real) > 4) ? 1792u : 896u;
    static constexpr std::size_t kStorageAlign = 16u;

    explicit TargetInEKFCore(
        Core::Real fx = Core::Real(600.0),
        Core::Real fy = Core::Real(600.0),
        Core::Real cx = Core::Real(320.0),
        Core::Real cy = Core::Real(240.0),
        Core::Real target_real_width = Core::Real(0.45),
        const Core::Mat3r* cam_to_body_rot = nullptr
    ) noexcept;
    ~TargetInEKFCore() noexcept;

    TargetInEKFCore(const TargetInEKFCore&) = delete;
    TargetInEKFCore& operator=(const TargetInEKFCore&) = delete;
    TargetInEKFCore(TargetInEKFCore&&) = delete;
    TargetInEKFCore& operator=(TargetInEKFCore&&) = delete;

    void reset() noexcept;

    void pixel_to_world_bearing_and_depth(
        const Core::Vec2r& uv,
        Core::Real w_px,
        const Core::Mat3r& self_rot_world,
        const Core::Vec3r* omega_self,
        Core::Real shutter_dt,
        Core::Vec3r& out_bearing,
        Core::Real& out_depth
    ) const noexcept;

    void predict(Core::Real dt) noexcept;

    void update(
        const Core::Vec2r& uv,
        Core::Real w_px,
        const Core::Vec3r& self_pos_world,
        const Core::Mat3r& self_rot_world,
        Core::Real dt,
        Core::Real latency_sec,
        const Core::Vec3r* omega_self,
        Core::Real shutter_dt,
        const Core::Vec3r* target_accel_est,
        Core::Vec3r& out_future_pos,
        Core::Vec3r& out_vel
    ) noexcept;

private:
    alignas(kStorageAlign) std::byte storage_[kStorageSize]{};
};
} // namespace AeroKit::Estimation
