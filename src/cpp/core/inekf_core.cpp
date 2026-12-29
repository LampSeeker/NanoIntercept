#include "eigen_workspace.hpp"
#include "inekf_core.hpp"

#include <aerokit/estimation/inekf.hpp>

#include <algorithm>
#include <cmath>
#include <new>

namespace guidance::core {

Mat3r skew(const Vec3r& v) noexcept {
    Mat3r m;
    m << Real(0.0), -v.z(), v.y(),
         v.z(), Real(0.0), -v.x(),
         -v.y(), v.x(), Real(0.0);
    return m;
}

void so3_exp_and_left_jacobian(const Vec3r& phi, Mat3r& out_rot, Mat3r& out_jl) noexcept {
    const Real theta = phi.norm();
    const Mat3r phi_hat = skew(phi);
    const Mat3r phi_hat_sq = phi_hat * phi_hat;
    const Mat3r eye3 = Mat3r::Identity();

    if (theta < Real(1e-5)) {
        out_rot = eye3 + phi_hat + Real(0.5) * phi_hat_sq;
        out_jl = eye3 + Real(0.5) * phi_hat + (Real(1.0) / Real(6.0)) * phi_hat_sq;
        return;
    }
    const Real sin_t = std::sin(theta);
    const Real cos_t = std::cos(theta);
    const Real t2 = theta * theta;
    const Real c1 = sin_t / theta;
    const Real c2 = (Real(1.0) - cos_t) / t2;
    const Real c3 = (theta - sin_t) / (t2 * theta);

    out_rot = eye3 + c1 * phi_hat + c2 * phi_hat_sq;
    out_jl = eye3 + c2 * phi_hat + c3 * phi_hat_sq;
}

Mat5r exp_se23(const Vec9r& xi) noexcept {
    Mat3r rot, j_l;
    so3_exp_and_left_jacobian(xi.head<3>(), rot, j_l);
    Mat5r out = Mat5r::Identity();
    out.block<3, 3>(0, 0) = rot;
    out.block<3, 1>(0, 3) = j_l * xi.segment<3>(3);
    out.block<3, 1>(0, 4) = j_l * xi.segment<3>(6);
    return out;
}

Vec9r log_se23(const Mat5r& x) noexcept {
    const Mat3r rot = x.block<3, 3>(0, 0);
    const Real trace_val = std::clamp((rot.trace() - Real(1.0)) * Real(0.5), Real(-1.0), Real(1.0));
    const Real theta = std::acos(trace_val);

    Mat3r phi_hat, j_l_inv;
    const Mat3r eye3 = Mat3r::Identity();

    if (theta < Real(1e-5)) {
        phi_hat = Real(0.5) * (rot - rot.transpose());
        j_l_inv = eye3 - Real(0.5) * phi_hat + (Real(1.0) / Real(12.0)) * (phi_hat * phi_hat);
    } else {
        phi_hat = (theta / (Real(2.0) * std::sin(theta))) * (rot - rot.transpose());
        const Real half_theta = Real(0.5) * theta;
        const Real cot_half = std::cos(half_theta) / std::sin(half_theta);
        const Real c = (Real(1.0) - half_theta * cot_half) / (theta * theta);
        j_l_inv = eye3 - Real(0.5) * phi_hat + c * (phi_hat * phi_hat);
    }

    Vec9r out;
    out.head<3>() << phi_hat(2, 1), phi_hat(0, 2), phi_hat(1, 0);
    out.segment<3>(3) = j_l_inv * x.block<3, 1>(0, 3);
    out.segment<3>(6) = j_l_inv * x.block<3, 1>(0, 4);
    return out;
}

Mat3r compensate_shutter_imu_rotation(
    const Mat3r& self_rot_world,
    const Vec3r* omega_self,
    Real shutter_dt
) noexcept {
    if (omega_self == nullptr || std::abs(shutter_dt) < Real(1e-7)) {
        return self_rot_world;
    }
    Mat3r delta_rot, unused_jl;
    so3_exp_and_left_jacobian((*omega_self) * shutter_dt, delta_rot, unused_jl);
    return self_rot_world * delta_rot;
}

TargetInEKFCore::TargetInEKFCore(
    Real fx, Real fy, Real cx, Real cy, Real target_real_width, const Mat3r* cam_to_body_rot
) noexcept
    : fx_(fx),
      fy_(fy),
      cx_(cx),
      cy_(cy),
      W_real_(target_real_width),
      R_c_b_(cam_to_body_rot != nullptr ? *cam_to_body_rot : Mat3r::Identity()) {
    Q.diagonal() << Real(0.05), Real(0.05), Real(0.05),
                    Real(1.5), Real(1.5), Real(1.5),
                    Real(0.2), Real(0.2), Real(0.2);
    reset();
}

void TargetInEKFCore::reset() noexcept {
    X.setIdentity();
    P.setZero();
    P.diagonal() << Real(0.1), Real(0.1), Real(0.1),
                    Real(5.0), Real(5.0), Real(5.0),
                    Real(2.0), Real(2.0), Real(2.0);
    initialized = false;
}

void TargetInEKFCore::pixel_to_world_bearing_and_depth(
    const Vec2r& uv,
    Real w_px,
    const Mat3r& self_rot_world,
    const Vec3r* omega_self,
    Real shutter_dt,
    Vec3r& out_bearing,
    Real& out_depth
) const noexcept {
    const Vec3r p_norm((uv.x() - cx_) / fx_, (uv.y() - cy_) / fy_, Real(1.0));
    const Vec3r b_cam = p_norm.normalized();
    const Mat3r rot_aligned = compensate_shutter_imu_rotation(self_rot_world, omega_self, shutter_dt);
    Vec3r b_world = rot_aligned * R_c_b_ * b_cam;
    b_world /= std::max(b_world.norm(), Real(1e-7));
    out_bearing = b_world;
    out_depth = (fx_ * W_real_) / std::max(w_px, Real(1.0));
}

void TargetInEKFCore::predict(Real dt) noexcept {
    const Vec3r v = X.block<3, 1>(0, 3);
    const Vec3r p = X.block<3, 1>(0, 4);
    X.block<3, 1>(0, 4) = p + v * dt;

    Mat9r a_mat = Mat9r::Zero();
    a_mat.block<3, 3>(6, 3) = Mat3r::Identity();
    const Mat9r phi = Mat9r::Identity() + a_mat * dt;
    P = phi * P * phi.transpose() + Q * dt;
}

void TargetInEKFCore::update(
    const Vec2r& uv,
    Real w_px,
    const Vec3r& self_pos,
    const Mat3r& self_rot_world,
    Real dt,
    Real latency_sec,
    const Vec3r* omega_self,
    Real shutter_dt,
    const Vec3r* target_accel_est,
    Vec3r& out_future_pos,
    Vec3r& out_vel
) noexcept {
    Vec3r b_world;
    Real est_depth = Real(0.0);
    pixel_to_world_bearing_and_depth(uv, w_px, self_rot_world, omega_self, shutter_dt, b_world, est_depth);
    const Vec3r z_pos_world = self_pos + est_depth * b_world;

    if (!initialized) {
        X.block<3, 1>(0, 4) = z_pos_world;
        initialized = true;
        out_future_pos = z_pos_world;
        out_vel = Vec3r::Zero();
        return;
    }

    predict(dt);

    const Vec3r p_pred = X.block<3, 1>(0, 4);
    const Vec3r rel_p = p_pred - self_pos;
    const Real dist = std::max(rel_p.norm(), Real(1e-3));
    const Vec3r b_pred = rel_p / dist;

    Vec4r innovation;
    innovation.head<3>() = b_world - b_pred;
    innovation(3) = est_depth - dist;

    const Mat3r proj_perp = (Mat3r::Identity() - b_pred * b_pred.transpose()) / dist;
    Mat4x9r h_mat = Mat4x9r::Zero();
    h_mat.block<3, 3>(0, 6) = proj_perp;
    h_mat.block<1, 3>(3, 6) = b_pred.transpose();

    Mat4r r_cov = Mat4r::Zero();
    const Real depth_std = depth_rel_std * dist;
    const Real depth_var = std::max(
        Real(0.5),
        depth_rel_std > Real(0.0) ? (depth_std * depth_std) : (Real(0.15) * dist)
    );
    r_cov.diagonal() << bearing_var, bearing_var, bearing_var, depth_var;

    const Mat4r s_mat = h_mat * P * h_mat.transpose() + r_cov;
    const Mat4r s_inv = s_mat.inverse();
    if (s_inv.allFinite()) {
        const Mat9x4r k_gain = P * h_mat.transpose() * s_inv;
        const Vec9r xi = k_gain * innovation;
        if (xi.allFinite()) {
            X = exp_se23(xi) * X;
            const Mat9r i_kh = Mat9r::Identity() - k_gain * h_mat;
            P = i_kh * P * i_kh.transpose() + k_gain * r_cov * k_gain.transpose();
        }
    }

    const Vec3r est_pos = X.block<3, 1>(0, 4);
    const Vec3r est_vel = X.block<3, 1>(0, 3);
    out_future_pos = est_pos + est_vel * latency_sec;
    if (target_accel_est != nullptr) {
        out_future_pos += Real(0.5) * (*target_accel_est) * (latency_sec * latency_sec);
    }
    out_vel = est_vel;
}

} // namespace guidance::core

namespace AeroKit::Estimation {

namespace {
using Impl = ::guidance::core::TargetInEKFCore;

static_assert(sizeof(Impl) <= TargetInEKFCore::kStorageSize, "TargetInEKFCore static storage too small");
static_assert(alignof(Impl) <= TargetInEKFCore::kStorageAlign, "TargetInEKFCore static storage under-aligned");

inline Impl* as_impl(std::byte* storage) noexcept {
    return std::launder(reinterpret_cast<Impl*>(storage));
}

inline const Impl* as_impl(const std::byte* storage) noexcept {
    return std::launder(reinterpret_cast<const Impl*>(storage));
}
} // namespace

TargetInEKFCore::TargetInEKFCore(
    Core::Real fx,
    Core::Real fy,
    Core::Real cx,
    Core::Real cy,
    Core::Real target_real_width,
    const Core::Mat3r* cam_to_body_rot
) noexcept {
    ::new (static_cast<void*>(storage_)) Impl(fx, fy, cx, cy, target_real_width, cam_to_body_rot);
}

TargetInEKFCore::~TargetInEKFCore() noexcept {
    as_impl(storage_)->~Impl();
}

void TargetInEKFCore::reset() noexcept {
    as_impl(storage_)->reset();
}

void TargetInEKFCore::pixel_to_world_bearing_and_depth(
    const Core::Vec2r& uv,
    Core::Real w_px,
    const Core::Mat3r& self_rot_world,
    const Core::Vec3r* omega_self,
    Core::Real shutter_dt,
    Core::Vec3r& out_bearing,
    Core::Real& out_depth
) const noexcept {
    as_impl(storage_)->pixel_to_world_bearing_and_depth(
        uv, w_px, self_rot_world, omega_self, shutter_dt, out_bearing, out_depth
    );
}

void TargetInEKFCore::predict(Core::Real dt) noexcept {
    as_impl(storage_)->predict(dt);
}

void TargetInEKFCore::update(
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
) noexcept {
    as_impl(storage_)->update(
        uv,
        w_px,
        self_pos_world,
        self_rot_world,
        dt,
        latency_sec,
        omega_self,
        shutter_dt,
        target_accel_est,
        out_future_pos,
        out_vel
    );
}

} // namespace AeroKit::Estimation
