#include "guidance_3d_core.hpp"

#include <algorithm>
#include <cmath>

namespace guidance::core {

Vec3r vee_map(const Mat3r& m) noexcept {
    return {m(2, 1), m(0, 2), m(1, 0)};
}

GuidanceController3DCore::GuidanceController3DCore(
    Real nav_constant, Real max_accel, Real mass_kg,
    Real attitude_kp, Real min_effective_range, Real min_vertical_accel
) noexcept
    : N_(nav_constant),
      a_max_(max_accel),
      mass_(mass_kg),
      k_R_(attitude_kp),
      min_effective_range_(min_effective_range),
      min_vertical_accel_(min_vertical_accel) {}

Vec3r GuidanceController3DCore::clip_accel(const Vec3r& a_cmd) const noexcept {
    const Real accel_norm = a_cmd.norm();
    if (accel_norm > a_max_ && accel_norm > Real(1e-9)) {
        return (a_cmd / accel_norm) * a_max_;
    }
    return a_cmd;
}

GuidanceStatus GuidanceController3DCore::compute_pursuit_accel(
    const Vec3r& p_self,
    const Vec3r& v_self,
    const Vec3r& p_tgt,
    const Vec3r& v_tgt,
    const Vec3r* target_accel,
    GuidanceMode mode,
    PursuitResult& out
) const noexcept {
    const Vec3r r_vec = p_tgt - p_self;
    const Real dist = std::max(r_vec.norm(), Real(1e-3));
    const Vec3r u_r = r_vec / dist;

    const Vec3r v_rel = v_tgt - v_self;
    const Real v_closing = -v_rel.dot(u_r);
    const Vec3r omega_los = r_vec.cross(v_rel) / (dist * dist);

    const Real eff_dist = std::max(dist, min_effective_range_);
    const Vec3r omega_los_cmd = r_vec.cross(v_rel) / (eff_dist * eff_dist);
    const Real terminal_taper = std::min(Real(1.0), dist / std::max(min_effective_range_, Real(1e-3)));

    Vec3r u_ref;
    if (mode == GuidanceMode::TPNG) {
        u_ref = u_r;
    } else if (mode == GuidanceMode::VectorPNG) {
        const Real self_speed = v_self.norm();
        u_ref = (self_speed > Real(0.5)) ? Vec3r(v_self / self_speed) : u_r;
    } else {
        out = {};
        return GuidanceStatus::InvalidMode;
    }

    Vec3r a_cmd = N_ * std::max(v_closing, Real(1.0)) * omega_los_cmd.cross(u_ref) * terminal_taper;
    if (target_accel != nullptr) {
        const Vec3r& a_t = *target_accel;
        const Vec3r a_target_perp = a_t - a_t.dot(u_r) * u_r;
        a_cmd += Real(0.5) * N_ * a_target_perp * terminal_taper;
    }

    out.a_cmd = clip_accel(a_cmd);
    out.omega_los = omega_los;
    out.v_closing = v_closing;
    return GuidanceStatus::Ok;
}

Vec3r GuidanceController3DCore::compute_range_free_los_rate(
    const Vec3r& bearing_world,
    const Vec3r& apparent_bearing_rate_world,
    const Vec3r* omega_self_world
) noexcept {
    const Vec3r b_w = bearing_world / std::max(bearing_world.norm(), Real(1e-9));
    Vec3r b_dot_inertial = apparent_bearing_rate_world;
    if (omega_self_world != nullptr) {
        b_dot_inertial += omega_self_world->cross(b_w);
    }
    return b_w.cross(b_dot_inertial);
}

PursuitResult GuidanceController3DCore::compute_range_free_pursuit_accel(
    const Vec3r& bearing_world,
    const Vec3r& apparent_bearing_rate_world,
    const Vec3r* omega_self_world,
    const Vec3r& self_vel,
    Real assumed_closing_speed
) const noexcept {
    const Vec3r b_w = bearing_world / std::max(bearing_world.norm(), Real(1e-9));
    const Vec3r omega_los = compute_range_free_los_rate(b_w, apparent_bearing_rate_world, omega_self_world);

    const Real speed = self_vel.norm();
    const Vec3r u_m = (speed > Real(0.5)) ? Vec3r(self_vel / speed) : b_w;
    const Real k_nav = N_ * assumed_closing_speed;

    return {clip_accel(k_nav * omega_los.cross(u_m)), omega_los, assumed_closing_speed};
}

Vec3r GuidanceController3DCore::compute_collision_avoidance_accel(
    const Vec3r& p_self,
    const Vec3r& v_self,
    const Vec3r& p_obs,
    const Vec3r& v_obs,
    Real safe_radius
) const noexcept {
    const Vec3r r_vec = p_obs - p_self;
    const Real dist = std::max(r_vec.norm(), Real(1e-3));
    const Vec3r u_r = r_vec / dist;

    const Vec3r v_rel = v_obs - v_self;
    const Real v_closing = -v_rel.dot(u_r);
    if (v_closing <= Real(0.1)) {
        return Vec3r::Zero();
    }

    const Real t_go = dist / v_closing;
    const Vec3r zem = r_vec + v_rel * t_go;
    const Real zem_dist = zem.norm();
    if (zem_dist >= safe_radius) {
        return Vec3r::Zero();
    }

    Vec3r u_avoid;
    if (zem_dist < Real(1e-3)) {
        u_avoid = u_r.cross(Vec3r(Real(0.0), Real(0.0), Real(1.0)));
        Real norm_u = u_avoid.norm();
        if (norm_u < Real(1e-3)) {
            u_avoid = u_r.cross(Vec3r(Real(1.0), Real(0.0), Real(0.0)));
            norm_u = u_avoid.norm();
        }
        u_avoid /= std::max(norm_u, Real(1e-3));
    } else {
        u_avoid = -(zem / zem_dist);
    }

    const Vec3r a_avoid = (Real(2.0) * (safe_radius - zem_dist) / std::max(t_go * t_go, Real(0.05))) * u_avoid;
    return clip_accel(a_avoid);
}

AttitudeResult GuidanceController3DCore::accel_to_attitude_rates(
    const Vec3r& a_cmd,
    const Mat3r& r_self,
    const Vec3r& los
) const noexcept {
    Vec3r a = a_cmd;
    a.z() = std::max(a.z(), min_vertical_accel_);

    const Vec3r f_des = mass_ * (a - gravity_);
    const Real thrust_des = f_des.norm();
    const Vec3r z_b_des = f_des / std::max(thrust_des, Real(1e-5));

    Vec3r heading_vec(los.x(), los.y(), Real(0.0));
    if (heading_vec.norm() < Real(1e-3)) {
        heading_vec = r_self.col(0);
    }
    Vec3r x_c_des = heading_vec / std::max(heading_vec.norm(), Real(1e-9));

    Vec3r y_b_des = z_b_des.cross(x_c_des);
    Real y_norm = y_b_des.norm();
    if (y_norm < Real(1e-5)) {
        x_c_des = (std::abs(z_b_des.x()) < Real(0.9))
            ? Vec3r(Real(1.0), Real(0.0), Real(0.0))
            : Vec3r(Real(0.0), Real(1.0), Real(0.0));
        y_b_des = z_b_des.cross(x_c_des);
        y_norm = y_b_des.norm();
    }
    y_b_des /= std::max(y_norm, Real(1e-5));
    const Vec3r x_b_des = y_b_des.cross(z_b_des);

    Mat3r r_des;
    r_des.col(0) = x_b_des;
    r_des.col(1) = y_b_des;
    r_des.col(2) = z_b_des;

    const Mat3r err_mat = Real(0.5) * (r_des.transpose() * r_self - r_self.transpose() * r_des);
    const Vec3r e_r = vee_map(err_mat);
    return {thrust_des, -k_R_ * e_r, r_des};
}

} // namespace guidance::core
