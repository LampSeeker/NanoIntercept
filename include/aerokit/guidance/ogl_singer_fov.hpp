#pragma once

#include "../core/types.hpp"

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

struct PropagatedTargetState {
    Vec3r pos = Vec3r::Zero();
    Vec3r vel = Vec3r::Zero();
    Vec3r accel = Vec3r::Zero();
};

struct OglSingerFovParams {
    Real autopilot_tau = Real(0.055);       // 1st-order airframe/actuator lag tau [s]
    Real t_go_min = Real(0.12);             // Terminal guard threshold [s]
    Real max_gain_mult = Real(1.85);        // OGL normalized gain multiplier cap
    Real singer_tau_m = Real(0.32);         // Singer target maneuver time constant [s]
    Real fov_half_angle_rad = Real(1.3962634); // OV5647 half FOV (80 deg) [rad]
    Real fov_deadzone_ratio = Real(0.80);   // Non-interfering inner deadzone ratio
    Real fov_barrier_gain = Real(0.75);     // Max inward pull fraction of a_max
    Real closing_floor_ratio = Real(0.50);  // Min effective closing speed fraction of ||v_m||
};

[[nodiscard]] PropagatedTargetState propagate_target_state(
    const Vec3r& det_pos,
    const Vec3r& det_vel,
    const Vec3r* det_accel,
    Real latency_sec,
    Real max_latency_sec = Real(0.20)
) noexcept;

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

    void set_ogl_params(const OglSingerFovParams& params) noexcept;
    [[nodiscard]] const OglSingerFovParams& ogl_params() const noexcept;

    [[nodiscard]] Vec3r clip_accel(const Vec3r& a_cmd) const noexcept;

    [[nodiscard]] Vec3r apply_fov_barrier(
        const Vec3r& a_base,
        const Vec3r& u_r,
        const Vec3r& u_cam
    ) const noexcept;

    [[nodiscard]] GuidanceStatus compute_pursuit_accel(
        const Vec3r& self_pos,
        const Vec3r& self_vel,
        const Vec3r& target_pos,
        const Vec3r& target_vel,
        const Vec3r* target_accel,
        GuidanceMode mode,
        PursuitResult& out,
        const Vec3r* self_accel = nullptr,
        const Vec3r* self_boresight = nullptr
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
    OglSingerFovParams ogl_{};
};

} // namespace guidance::core

namespace AeroKit::Guidance {
using ::guidance::core::GuidanceController3DCore;
using ::guidance::core::PursuitResult;
using ::guidance::core::AttitudeResult;
using ::guidance::core::OglSingerFovParams;
using ::guidance::core::GuidanceMode;
using ::guidance::core::GuidanceStatus;
using ::guidance::core::PropagatedTargetState;
using ::guidance::core::propagate_target_state;
} // namespace AeroKit::Guidance
