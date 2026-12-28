#pragma once

#include "core_types.hpp"

namespace guidance::core {

[[nodiscard]] Vec3r vee_map(const Mat3r& skew_mat) noexcept;

struct PursuitResult {
    Vec3r a_cmd = Vec3r::Zero();
    Vec3r omega_los = Vec3r::Zero();
    Real v_closing = Real(0);
};

struct AttitudeResult {
    Real thrust_des = Real(0);
    Vec3r omega_des = Vec3r::Zero();
    Mat3r r_des = Mat3r::Identity();
};

class GuidanceController3DCore {
public:
    explicit GuidanceController3DCore(
        Real nav_constant = Real(4.0),
        Real max_accel = Real(15.0),
        Real mass_kg = Real(1.2),
        Real attitude_kp = Real(6.0),
        Real min_effective_range = Real(3.0),
        Real min_vertical_accel = Real(-6.0)
    ) noexcept;

    [[nodiscard]] Vec3r clip_accel(const Vec3r& a_cmd) const noexcept;

    [[nodiscard]] GuidanceStatus compute_pursuit_accel(
        const Vec3r& self_pos,
        const Vec3r& self_vel,
        const Vec3r& target_pos,
        const Vec3r& target_vel,
        const Vec3r* target_accel,
        GuidanceMode mode,
        PursuitResult& out
    ) const noexcept;

    [[nodiscard]] static Vec3r compute_range_free_los_rate(
        const Vec3r& bearing_world,
        const Vec3r& apparent_bearing_rate_world,
        const Vec3r* omega_self_world = nullptr
    ) noexcept;

    [[nodiscard]] PursuitResult compute_range_free_pursuit_accel(
        const Vec3r& bearing_world,
        const Vec3r& apparent_bearing_rate_world,
        const Vec3r* omega_self_world,
        const Vec3r& self_vel,
        Real assumed_closing_speed = Real(30.0)
    ) const noexcept;

    [[nodiscard]] Vec3r compute_collision_avoidance_accel(
        const Vec3r& self_pos,
        const Vec3r& self_vel,
        const Vec3r& obs_pos,
        const Vec3r& obs_vel,
        Real safe_radius = Real(3.0)
    ) const noexcept;

    [[nodiscard]] AttitudeResult accel_to_attitude_rates(
        const Vec3r& a_cmd,
        const Mat3r& self_rot_world,
        const Vec3r& target_los_vec
    ) const noexcept;

private:
    Real N_;
    Real a_max_;
    Real mass_;
    Real k_R_;
    Real min_effective_range_;
    Real min_vertical_accel_;
    Vec3r gravity_{Real(0.0), Real(0.0), Real(-9.81)};
};

} // namespace guidance::core
