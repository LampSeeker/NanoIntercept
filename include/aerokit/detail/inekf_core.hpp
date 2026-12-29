#pragma once

#include "../core/types.hpp"

namespace guidance::core {

[[nodiscard]] Mat3r skew(const Vec3r& v) noexcept;
void so3_exp_and_left_jacobian(const Vec3r& phi, Mat3r& out_rot, Mat3r& out_jl) noexcept;
[[nodiscard]] Mat5r exp_se23(const Vec9r& xi) noexcept;
[[nodiscard]] Vec9r log_se23(const Mat5r& mat) noexcept;

[[nodiscard]] Mat3r compensate_shutter_imu_rotation(
    const Mat3r& self_rot_world,
    const Vec3r* omega_self = nullptr,
    Real shutter_dt = Real(0.0)
) noexcept;

class TargetInEKFCore {
public:
    explicit TargetInEKFCore(
        Real fx = Real(600.0),
        Real fy = Real(600.0),
        Real cx = Real(320.0),
        Real cy = Real(240.0),
        Real target_real_width = Real(0.45),
        const Mat3r* cam_to_body_rot = nullptr
    ) noexcept;

    void reset() noexcept;

    void pixel_to_world_bearing_and_depth(
        const Vec2r& uv,
        Real w_px,
        const Mat3r& self_rot_world,
        const Vec3r* omega_self,
        Real shutter_dt,
        Vec3r& out_bearing,
        Real& out_depth
    ) const noexcept;

    void predict(Real dt) noexcept;

    void update(
        const Vec2r& uv,
        Real w_px,
        const Vec3r& self_pos_world,
        const Mat3r& self_rot_world,
        Real dt,
        Real latency_sec,
        const Vec3r* omega_self,
        Real shutter_dt,
        const Vec3r* target_accel_est,
        Vec3r& out_future_pos,
        Vec3r& out_vel
    ) noexcept;

    Mat5r X = Mat5r::Identity();
    Mat9r P = Mat9r::Zero();
    Mat9r Q = Mat9r::Zero();
    bool initialized = false;

    Real bearing_var = Real(0.005);
    Real depth_rel_std = Real(0.0);

private:
    Real fx_, fy_, cx_, cy_, W_real_;
    Mat3r R_c_b_;
};

} // namespace guidance::core
