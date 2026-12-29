#include "guidance_3d_core.hpp"
#include "residual_mlp_weights.hpp"

#include <algorithm>
#include <cmath>

namespace guidance::core {

namespace {

[[nodiscard]] Real smoothstep_unit(Real x) noexcept {
    const Real c = std::clamp(x, Real(0.0), Real(1.0));
    return c * c * (Real(3.0) - Real(2.0) * c);
}

} // namespace

Vec3r vee_map(const Mat3r& m) noexcept {
    return {m(2, 1), m(0, 2), m(1, 0)};
}

PropagatedTargetState propagate_target_state(
    const Vec3r& det_pos,
    const Vec3r& det_vel,
    const Vec3r* det_accel,
    Real latency_sec,
    Real max_latency_sec
) noexcept {
    const Real dt_max = std::max(max_latency_sec, Real(0.0));
    const Real dt = std::clamp(latency_sec, Real(0.0), dt_max);
    PropagatedTargetState out{};
    out.accel = (det_accel != nullptr) ? *det_accel : Vec3r::Zero();
    out.pos = det_pos + det_vel * dt + Real(0.5) * out.accel * (dt * dt);
    out.vel = det_vel + out.accel * dt;
    return out;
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

void GuidanceController3DCore::set_ogl_params(const OglSingerFovParams& params) noexcept {
    ogl_ = params;
}

const OglSingerFovParams& GuidanceController3DCore::ogl_params() const noexcept {
    return ogl_;
}

Vec3r GuidanceController3DCore::clip_accel(const Vec3r& a_cmd) const noexcept {
    const Real accel_norm = a_cmd.norm();
    if (accel_norm > a_max_ && accel_norm > Real(1e-9)) {
        return (a_cmd / accel_norm) * a_max_;
    }
    return a_cmd;
}

Vec3r GuidanceController3DCore::apply_fov_barrier(
    const Vec3r& a_base,
    const Vec3r& u_r,
    const Vec3r& u_cam
) const noexcept {
    const Real theta_max = std::max(ogl_.fov_half_angle_rad, Real(1e-3));
    const Real theta_on = theta_max * std::clamp(ogl_.fov_deadzone_ratio, Real(0.0), Real(0.99));
    const Real cos_theta = std::clamp(u_cam.dot(u_r), Real(-1.0), Real(1.0));
    if (cos_theta >= std::cos(theta_on)) {
        return clip_accel(a_base);
    }

    const Real theta = std::acos(cos_theta);
    const Real denom = std::max(theta_max - theta_on, Real(1e-4));
    const Real eta = std::clamp((theta - theta_on) / denom, Real(0.0), Real(1.0));

    const Vec3r pull_raw = u_r - u_r.dot(u_cam) * u_cam;
    const Real pull_norm_sq = pull_raw.squaredNorm();
    // Guard against collinear 0/180 deg singularity so no zero-vector/NaN propagates.
    if (pull_norm_sq < Real(1e-8)) {
        return clip_accel(a_base);
    }

    const Vec3r d_hat_pull = pull_raw / std::sqrt(pull_norm_sq);
    const Real req_inward = ogl_.fov_barrier_gain * a_max_ - a_base.dot(d_hat_pull);
    if (req_inward <= Real(0.0)) {
        return clip_accel(a_base);
    }
    return clip_accel(a_base + (eta * eta * req_inward) * d_hat_pull);
}

GuidanceStatus GuidanceController3DCore::compute_pursuit_accel(
    const Vec3r& p_self,
    const Vec3r& v_self,
    const Vec3r& p_tgt,
    const Vec3r& v_tgt,
    const Vec3r* target_accel,
    GuidanceMode mode,
    PursuitResult& out,
    const Vec3r* self_accel,
    const Vec3r* self_boresight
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

    if (mode == GuidanceMode::OglSingerFov || mode == GuidanceMode::OglSingerFovRL) {
        const Real self_speed = v_self.norm();
        const Vec3r u_m = (self_speed > Real(1e-3)) ? Vec3r(v_self / self_speed) : u_r;

        Vec3r u_cam = u_m;
        if (self_boresight != nullptr) {
            const Real b_norm_sq = self_boresight->squaredNorm();
            if (b_norm_sq > Real(1e-8)) {
                u_cam = (*self_boresight) / std::sqrt(b_norm_sq);
            }
        }

        const Real v_closing_eff = std::max({v_closing, Real(1.0), ogl_.closing_floor_ratio * self_speed});
        const Real t_go = dist / v_closing_eff;

        const Real t_go_min = std::max(ogl_.t_go_min, Real(1e-3));
        const Real tau = ogl_.autopilot_tau;
        Real gamma_clamped = Real(1.0);
        Real k_lag = Real(0.0);
        Real s_blend = Real(0.0);

        if (tau > Real(1e-4)) {
            const Real x_min = std::max(t_go_min / tau, Real(1.5));
            const Real x_eval = std::max(t_go / tau, x_min);
            const Real e1 = std::exp(-x_eval);
            const Real e2 = e1 * e1;
            const Real g_x = e1 + x_eval - Real(1.0);
            const Real x2 = x_eval * x_eval;
            const Real x3 = x2 * x_eval;
            const Real num = Real(2.0) * x2 * g_x;
            const Real den = Real(2.0) * x3 + Real(3.0) + Real(6.0) * x_eval
                - Real(6.0) * x2 - Real(12.0) * x_eval * e1 - Real(3.0) * e2;
            if (den > Real(1e-6)) {
                gamma_clamped = std::clamp(num / den, Real(1.0), std::max(ogl_.max_gain_mult, Real(1.0)));
                k_lag = g_x / x2;
            }
            s_blend = smoothstep_unit((t_go - Real(0.25) * t_go_min) / (Real(0.75) * t_go_min));
        }

        const Real n_eff = N_ * (Real(1.0) + s_blend * (gamma_clamped - Real(1.0)));
        Vec3r a_raw = n_eff * v_closing_eff * omega_los_cmd.cross(u_m);

        if (self_accel != nullptr && s_blend > Real(0.0) && k_lag > Real(0.0)) {
            const Vec3r a_m_perp = (*self_accel) - self_accel->dot(u_m) * u_m;
            a_raw -= (s_blend * n_eff * k_lag) * a_m_perp;
        }
        if (target_accel != nullptr) {
            const Vec3r& a_t = *target_accel;
            const Vec3r a_target_perp = a_t - a_t.dot(u_r) * u_r;
            const Real singer_decay = (ogl_.singer_tau_m > Real(1e-4))
                ? std::exp(-t_go / ogl_.singer_tau_m)
                : Real(0.0);
            a_raw += (Real(0.5) * n_eff * singer_decay) * a_target_perp;
        }

        Vec3r a_0 = (a_raw - a_raw.dot(u_m) * u_m) * terminal_taper;

        if (mode == GuidanceMode::OglSingerFovRL) {
            const float inv_amax = (a_max_ > Real(1e-6)) ? static_cast<float>(Real(1.0) / a_max_) : 0.0f;
            float obs[residual_rl::kObsDim] = {};
            // 0..2: thrust axis alignment residual proxy; 3..5: omega_body (0 in stateless call)
            if (self_accel != nullptr) {
                const Vec3r e_att = (a_0 - *self_accel) * static_cast<Real>(inv_amax);
                obs[0] = std::clamp(static_cast<float>(e_att.x()), -1.5f, 1.5f);
                obs[1] = std::clamp(static_cast<float>(e_att.y()), -1.5f, 1.5f);
                obs[2] = std::clamp(static_cast<float>(e_att.z()), -1.5f, 1.5f);
            }
            obs[6] = std::clamp(static_cast<float>(dist / Real(35.0)), 0.0f, 8.0f);
            obs[7] = std::clamp(static_cast<float>(v_closing / Real(100.0)), -1.0f, 2.0f);
            obs[8] = std::clamp(static_cast<float>(omega_los.x() / Real(4.0)), -3.0f, 3.0f);
            obs[9] = std::clamp(static_cast<float>(omega_los.y() / Real(4.0)), -3.0f, 3.0f);
            obs[10] = std::clamp(static_cast<float>(omega_los.z() / Real(4.0)), -3.0f, 3.0f);
            obs[11] = std::clamp(static_cast<float>(t_go / Real(1.5)), 0.0f, 2.0f);
            obs[12] = std::clamp(static_cast<float>(a_0.x()) * inv_amax, -1.5f, 1.5f);
            obs[13] = std::clamp(static_cast<float>(a_0.y()) * inv_amax, -1.5f, 1.5f);
            obs[14] = std::clamp(static_cast<float>(a_0.z()) * inv_amax, -1.5f, 1.5f);

            float u_rl[residual_rl::kActDim] = {};
            residual_rl::residual_mlp_forward(obs, u_rl);
            const Vec3r da(
                static_cast<Real>(u_rl[0] * residual_rl::kResidualMaxAccelMps2),
                static_cast<Real>(u_rl[1] * residual_rl::kResidualMaxAccelMps2),
                static_cast<Real>(u_rl[2] * residual_rl::kResidualMaxAccelMps2)
            );
            a_0 += da - da.dot(u_m) * u_m;
        }

        out.a_cmd = apply_fov_barrier(a_0, u_r, u_cam);
        out.omega_los = omega_los;
        out.v_closing = v_closing;
        return GuidanceStatus::Ok;
    }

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
