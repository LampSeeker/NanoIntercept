#include "module4_guidance_3d.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace guidance {

Eigen::Vector3d vee_map(const Eigen::Matrix3d& m) noexcept {
    return {m(2, 1), m(0, 2), m(1, 0)};
}

GuidanceController3D::GuidanceController3D(
    double nav_constant, double max_accel, double mass_kg,
    double attitude_kp, double min_effective_range, double min_vertical_accel
) noexcept
    : N_(nav_constant),
      a_max_(max_accel),
      mass_(mass_kg),
      k_R_(attitude_kp),
      min_effective_range_(min_effective_range),
      min_vertical_accel_(min_vertical_accel) {}

Eigen::Vector3d GuidanceController3D::clip_accel(const Eigen::Vector3d& a_cmd) const noexcept {
    const double accel_norm = a_cmd.norm();
    if (accel_norm > a_max_ && accel_norm > 1e-9) {
        return (a_cmd / accel_norm) * a_max_;
    }
    return a_cmd;
}

std::tuple<Eigen::Vector3d, Eigen::Vector3d, double> GuidanceController3D::compute_pursuit_accel(
    const Eigen::Vector3d& p_self,
    const Eigen::Vector3d& v_self,
    const Eigen::Vector3d& p_tgt,
    const Eigen::Vector3d& v_tgt,
    const std::optional<Eigen::Vector3d>& target_accel,
    std::string_view mode
) const {
    const Eigen::Vector3d r_vec = p_tgt - p_self;
    const double dist = std::max(r_vec.norm(), 1e-3);
    const Eigen::Vector3d u_r = r_vec / dist;

    const Eigen::Vector3d v_rel = v_tgt - v_self;
    const double v_closing = -v_rel.dot(u_r);
    const Eigen::Vector3d omega_los = r_vec.cross(v_rel) / (dist * dist);

    const double eff_dist = std::max(dist, min_effective_range_);
    const Eigen::Vector3d omega_los_cmd = r_vec.cross(v_rel) / (eff_dist * eff_dist);
    const double terminal_taper = std::min(1.0, dist / std::max(min_effective_range_, 1e-3));

    Eigen::Vector3d u_ref;
    if (mode == "tpng") {
        u_ref = u_r;
    } else if (mode == "vector_png") {
        const double self_speed = v_self.norm();
        u_ref = (self_speed > 0.5) ? (v_self / self_speed) : u_r;
    } else {
        throw std::invalid_argument("Unsupported guidance mode '" + std::string(mode) + "', expected 'vector_png' or 'tpng'");
    }

    Eigen::Vector3d a_cmd = N_ * std::max(v_closing, 1.0) * omega_los_cmd.cross(u_ref) * terminal_taper;

    if (target_accel.has_value()) {
        const Eigen::Vector3d& a_t = target_accel.value();
        const Eigen::Vector3d a_target_perp = a_t - a_t.dot(u_r) * u_r;
        a_cmd += 0.5 * N_ * a_target_perp * terminal_taper;
    }

    return {clip_accel(a_cmd), omega_los, v_closing};
}

Eigen::Vector3d GuidanceController3D::compute_range_free_los_rate(
    const Eigen::Vector3d& bearing_world,
    const Eigen::Vector3d& apparent_bearing_rate_world,
    const std::optional<Eigen::Vector3d>& omega_self_world
) noexcept {
    const Eigen::Vector3d b_w = bearing_world / std::max(bearing_world.norm(), 1e-9);
    Eigen::Vector3d b_dot_inertial = apparent_bearing_rate_world;
    if (omega_self_world.has_value()) {
        b_dot_inertial += omega_self_world.value().cross(b_w);
    }
    return b_w.cross(b_dot_inertial);
}

std::pair<Eigen::Vector3d, Eigen::Vector3d> GuidanceController3D::compute_range_free_pursuit_accel(
    const Eigen::Vector3d& bearing_world,
    const Eigen::Vector3d& apparent_bearing_rate_world,
    const std::optional<Eigen::Vector3d>& omega_self_world,
    const Eigen::Vector3d& self_vel,
    double assumed_closing_speed
) const noexcept {
    const Eigen::Vector3d b_w = bearing_world / std::max(bearing_world.norm(), 1e-9);
    const Eigen::Vector3d omega_los = compute_range_free_los_rate(b_w, apparent_bearing_rate_world, omega_self_world);

    const double speed = self_vel.norm();
    const Eigen::Vector3d u_m = (speed > 0.5) ? (self_vel / speed) : b_w;

    const double k_nav = N_ * assumed_closing_speed;
    return {clip_accel(k_nav * omega_los.cross(u_m)), omega_los};
}

Eigen::Vector3d GuidanceController3D::compute_collision_avoidance_accel(
    const Eigen::Vector3d& p_self,
    const Eigen::Vector3d& v_self,
    const Eigen::Vector3d& p_obs,
    const Eigen::Vector3d& v_obs,
    double safe_radius
) const noexcept {
    const Eigen::Vector3d r_vec = p_obs - p_self;
    const double dist = std::max(r_vec.norm(), 1e-3);
    const Eigen::Vector3d u_r = r_vec / dist;

    const Eigen::Vector3d v_rel = v_obs - v_self;
    const double v_closing = -v_rel.dot(u_r);
    if (v_closing <= 0.1) {
        return Eigen::Vector3d::Zero();
    }

    const double t_go = dist / v_closing;
    const Eigen::Vector3d zem = r_vec + v_rel * t_go;
    const double zem_dist = zem.norm();

    if (zem_dist >= safe_radius) {
        return Eigen::Vector3d::Zero();
    }

    Eigen::Vector3d u_avoid;
    if (zem_dist < 1e-3) {
        u_avoid = u_r.cross(Eigen::Vector3d{0.0, 0.0, 1.0});
        double norm_u = u_avoid.norm();
        if (norm_u < 1e-3) {
            u_avoid = u_r.cross(Eigen::Vector3d{1.0, 0.0, 0.0});
            norm_u = u_avoid.norm();
        }
        u_avoid /= std::max(norm_u, 1e-3);
    } else {
        u_avoid = -(zem / zem_dist);
    }

    const Eigen::Vector3d a_avoid = (2.0 * (safe_radius - zem_dist) / std::max(t_go * t_go, 0.05)) * u_avoid;
    return clip_accel(a_avoid);
}

std::tuple<double, Eigen::Vector3d, Eigen::Matrix3d> GuidanceController3D::accel_to_attitude_rates(
    const Eigen::Vector3d& a_cmd,
    const Eigen::Matrix3d& r_self,
    const Eigen::Vector3d& los
) const noexcept {
    Eigen::Vector3d a = a_cmd;
    a.z() = std::max(a.z(), min_vertical_accel_);

    const Eigen::Vector3d f_des = mass_ * (a - gravity_);
    const double thrust_des = f_des.norm();
    const Eigen::Vector3d z_b_des = f_des / std::max(thrust_des, 1e-5);

    Eigen::Vector3d heading_vec{los.x(), los.y(), 0.0};
    if (heading_vec.norm() < 1e-3) {
        heading_vec = r_self.col(0);
    }
    Eigen::Vector3d x_c_des = heading_vec / std::max(heading_vec.norm(), 1e-9);

    Eigen::Vector3d y_b_des = z_b_des.cross(x_c_des);
    double y_norm = y_b_des.norm();
    if (y_norm < 1e-5) {
        x_c_des = (std::abs(z_b_des.x()) < 0.9) ? Eigen::Vector3d{1.0, 0.0, 0.0} : Eigen::Vector3d{0.0, 1.0, 0.0};
        y_b_des = z_b_des.cross(x_c_des);
        y_norm = y_b_des.norm();
    }
    y_b_des /= std::max(y_norm, 1e-5);
    const Eigen::Vector3d x_b_des = y_b_des.cross(z_b_des);

    Eigen::Matrix3d r_des;
    r_des.col(0) = x_b_des;
    r_des.col(1) = y_b_des;
    r_des.col(2) = z_b_des;

    const Eigen::Matrix3d err_mat = 0.5 * (r_des.transpose() * r_self - r_self.transpose() * r_des);
    const Eigen::Vector3d e_r = vee_map(err_mat);
    return {thrust_des, -k_R_ * e_r, r_des};
}

} // namespace guidance
