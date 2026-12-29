#include <cassert>
#include <cmath>
#include <cstdio>
#include <type_traits>

#include "core_types.hpp"
#include "guidance_3d_core.hpp"
#include "inekf_core.hpp"
#include "ocsort_core.hpp"

#include <array>

using namespace guidance::core;

namespace {

void test_guidance_vector_png_and_tpng_match_finite() {
    GuidanceController3DCore ctrl(Real(4.0), Real(15.0), Real(1.2), Real(6.0), Real(3.0), Real(-6.0));
    const Vec3r p_self(Real(0.0), Real(0.0), Real(0.0));
    const Vec3r v_self(Real(10.0), Real(0.0), Real(0.0));
    const Vec3r p_tgt(Real(50.0), Real(5.0), Real(2.0));
    const Vec3r v_tgt(Real(-5.0), Real(3.0), Real(0.0));

    PursuitResult res_vpng{};
    assert(ctrl.compute_pursuit_accel(p_self, v_self, p_tgt, v_tgt, nullptr, GuidanceMode::VectorPNG, res_vpng) == GuidanceStatus::Ok);
    assert(res_vpng.a_cmd.allFinite());
    assert(res_vpng.a_cmd.norm() <= Real(15.001));
    assert(std::isfinite(res_vpng.v_closing) && res_vpng.v_closing > Real(0.0));

    PursuitResult res_tpng{};
    assert(ctrl.compute_pursuit_accel(p_self, v_self, p_tgt, v_tgt, nullptr, GuidanceMode::TPNG, res_tpng) == GuidanceStatus::Ok);
    assert(res_tpng.a_cmd.allFinite());
    assert(res_tpng.a_cmd.norm() <= Real(15.001));
}

void test_guidance_invalid_mode_returns_error() {
    GuidanceController3DCore ctrl;
    PursuitResult out{};
    const auto status = ctrl.compute_pursuit_accel(
        Vec3r::Zero(), Vec3r(Real(5.0), Real(0.0), Real(0.0)),
        Vec3r(Real(20.0), Real(0.0), Real(0.0)), Vec3r::Zero(),
        nullptr, static_cast<GuidanceMode>(99), out);
    assert(status == GuidanceStatus::InvalidMode);
}

void test_guidance_zero_distance_and_hover_attitude() {
    GuidanceController3DCore ctrl;
    PursuitResult out{};
    assert(ctrl.compute_pursuit_accel(
        Vec3r::Zero(), Vec3r::Zero(), Vec3r::Zero(), Vec3r::Zero(),
        nullptr, GuidanceMode::VectorPNG, out) == GuidanceStatus::Ok);
    assert(out.a_cmd.allFinite());
    assert(out.omega_los.allFinite());

    const AttitudeResult att = ctrl.accel_to_attitude_rates(
        Vec3r::Zero(), Mat3r::Identity(), Vec3r(Real(1.0), Real(0.0), Real(0.0)));
    assert(std::isfinite(att.thrust_des) && att.thrust_des > Real(0.0));
    assert(att.omega_des.allFinite());
    assert(att.r_des.allFinite());
}

void test_se23_exp_log_roundtrip() {
    Vec9r xi;
    xi << Real(0.1), Real(-0.2), Real(0.15), Real(1.2), Real(-0.5), Real(0.3), Real(3.0), Real(-1.5), Real(2.2);
    const Mat5r mat = exp_se23(xi);
    const Vec9r xi_back = log_se23(mat);
    const Real tol = std::is_same_v<Real, float> ? Real(1e-4) : Real(1e-9);
    assert((xi_back - xi).norm() < tol);
}

void test_inekf_constant_velocity_convergence() {
    TargetInEKFCore ekf(Real(600.0), Real(600.0), Real(320.0), Real(240.0), Real(0.45));
    const Vec3r p_true0(Real(2.0), Real(-1.0), Real(18.0));
    const Vec3r v_true(Real(1.5), Real(-0.5), Real(0.2));
    const Real dt = Real(0.05);
    Vec3r est_pos = Vec3r::Zero();
    Vec3r est_vel = Vec3r::Zero();

    for (int k = 0; k < 50; ++k) {
        const Vec3r p_t = p_true0 + v_true * (dt * static_cast<Real>(k));
        const Vec2r uv(
            Real(320.0) + Real(600.0) * p_t.x() / p_t.z(),
            Real(240.0) + Real(600.0) * p_t.y() / p_t.z()
        );
        const Real w_px = Real(600.0) * Real(0.45) / p_t.z();
        ekf.update(uv, w_px, Vec3r::Zero(), Mat3r::Identity(), dt, Real(0.0), nullptr, Real(0.0), nullptr, est_pos, est_vel);
    }

    const Vec3r p_end = p_true0 + v_true * (dt * Real(49.0));
    assert((est_pos - p_end).norm() < Real(1.0));
    assert((est_vel - v_true).norm() < Real(1.0));
}

void test_inekf_small_angle_and_zero_width() {
    Mat3r rot, jl;
    so3_exp_and_left_jacobian(Vec3r::Zero(), rot, jl);
    assert(rot.isApprox(Mat3r::Identity(), Real(1e-6)));
    assert(jl.isApprox(Mat3r::Identity(), Real(1e-6)));

    TargetInEKFCore ekf;
    Vec3r pos, vel;
    ekf.update(Vec2r(Real(320.0), Real(240.0)), Real(0.0), Vec3r::Zero(), Mat3r::Identity(), Real(0.02), Real(0.035), nullptr, Real(0.0), nullptr, pos, vel);
    assert(pos.allFinite() && vel.allFinite());
}

void test_ocsort_tracks_single_and_multiple_targets() {
    static OCSORTCore tracker(Real(0.2), Real(0.2), 30, 1);
    tracker.reset();
    std::array<TrackOutputCore, kMaxTracks> out{};

    int id_a = -1;
    int id_b = -1;
    for (int f = 0; f < 20; ++f) {
        const std::array<Detection2DCore, 2> dets{{
            {Real(100.0 + f * 2.0), Real(120.0), Real(30.0), Real(30.0), Real(0.9), 0},
            {Real(400.0 - f * 2.0), Real(200.0), Real(30.0), Real(30.0), Real(0.85), 0}
        }};
        const std::size_t n = tracker.update(dets, out, nullptr);
        assert(n == 2);
        if (f == 0) {
            id_a = out[0].track_id;
            id_b = out[1].track_id;
            assert(id_a != id_b);
        } else {
            bool saw_a = false, saw_b = false;
            for (std::size_t i = 0; i < n; ++i) {
                if (out[i].track_id == id_a) saw_a = true;
                if (out[i].track_id == id_b) saw_b = true;
            }
            assert(saw_a && saw_b);
        }
    }
}

void test_ocsort_applies_external_affine() {
    static OCSORTCore tracker(Real(0.2), Real(0.2), 30, 1);
    tracker.reset();
    std::array<TrackOutputCore, kMaxTracks> out{};

    const std::array<Detection2DCore, 1> d0{{
        {Real(200.0), Real(150.0), Real(30.0), Real(30.0), Real(0.9), 0}
    }};
    assert(tracker.update(d0, out, nullptr) == 1);
    const int orig_id = out[0].track_id;

    Mat3r affine = Mat3r::Identity();
    affine(0, 2) = Real(15.0);
    affine(1, 2) = Real(-10.0);

    const std::array<Detection2DCore, 1> d1{{
        {Real(215.0), Real(140.0), Real(30.0), Real(30.0), Real(0.9), 0}
    }};
    assert(tracker.update(d1, out, &affine) == 1);
    assert(out[0].track_id == orig_id);
}

void test_ocsort_pool_exhaustion() {
    static OCSORTCore tracker(Real(0.2), Real(0.2), 30, 1);
    tracker.reset();
    std::array<Detection2DCore, kMaxTracks + 5> dets{};
    for (std::size_t i = 0; i < dets.size(); ++i) {
        dets[i] = {Real(20.0 + i * 40.0), Real(100.0), Real(20.0), Real(20.0), Real(0.9), 0};
    }
    std::array<TrackOutputCore, kMaxTracks> out{};
    const std::size_t n = tracker.update(dets, out, nullptr);
    assert(n == kMaxTracks);
    assert(tracker.active_track_count() == kMaxTracks);
}

void test_ocsort_ring_buffer_wraparound_and_oru() {
    static OCSORTCore tracker(Real(0.2), Real(0.2), 30, 1);
    tracker.reset();
    std::array<TrackOutputCore, kMaxTracks> out{};
    int track_id = -1;

    for (int f = 0; f < static_cast<int>(kMaxObsHistory) + 12; ++f) {
        if (f >= 10 && f <= 12) {
            // 3-frame occlusion gap to exercise ORU recovery.
            const std::size_t n = tracker.update({}, out, nullptr);
            assert(n == 0);
            continue;
        }
        const std::array<Detection2DCore, 1> det{{
            {Real(100.0 + f * 3.0), Real(100.0), Real(30.0), Real(30.0), Real(0.9), 0}
        }};
        const std::size_t n = tracker.update(det, out, nullptr);
        assert(n == 1);
        if (f == 0) {
            track_id = out[0].track_id;
        } else {
            assert(out[0].track_id == track_id);
        }
        assert(std::isfinite(out[0].cx) && std::isfinite(out[0].cy));
    }
}

void print_parity_sample() {
    TargetInEKFCore ekf(Real(600.0), Real(600.0), Real(320.0), Real(240.0), Real(0.45));
    GuidanceController3DCore ctrl;
    const Vec3r p_true0(Real(2.0), Real(-1.0), Real(20.0));
    const Vec3r v_true(Real(1.2), Real(-0.4), Real(0.1));
    const Real dt = Real(0.05);
    Vec3r est_pos = Vec3r::Zero();
    Vec3r est_vel = Vec3r::Zero();

    for (int k = 0; k < 30; ++k) {
        const Vec3r p_t = p_true0 + v_true * (dt * static_cast<Real>(k));
        const Vec2r uv(
            Real(320.0) + Real(600.0) * p_t.x() / p_t.z(),
            Real(240.0) + Real(600.0) * p_t.y() / p_t.z()
        );
        const Real w_px = Real(600.0) * Real(0.45) / p_t.z();
        ekf.update(uv, w_px, Vec3r::Zero(), Mat3r::Identity(), dt, Real(0.035), nullptr, Real(0.0), nullptr, est_pos, est_vel);
    }

    PursuitResult pr{};
    assert(ctrl.compute_pursuit_accel(Vec3r::Zero(), Vec3r(Real(10.0), Real(0.0), Real(0.0)), est_pos, est_vel, nullptr, GuidanceMode::VectorPNG, pr) == GuidanceStatus::Ok);
    std::printf("PARITY %.6f %.6f %.6f %.6f %.6f %.6f\n",
                static_cast<double>(est_pos.x()), static_cast<double>(est_pos.y()), static_cast<double>(est_pos.z()),
                static_cast<double>(pr.a_cmd.x()), static_cast<double>(pr.a_cmd.y()), static_cast<double>(pr.a_cmd.z()));
    std::printf("SIZES OCSORTCore=%zu TargetInEKFCore=%zu GuidanceController3DCore=%zu\n",
                sizeof(OCSORTCore), sizeof(TargetInEKFCore), sizeof(GuidanceController3DCore));
}

void test_propagate_target_state_2nd_order_and_clamp() {
    const Vec3r p(Real(10.0), Real(2.0), Real(-5.0));
    const Vec3r v(Real(20.0), Real(-4.0), Real(3.0));
    const Vec3r a(Real(2.0), Real(6.0), Real(-4.0));
    const auto st = propagate_target_state(p, v, &a, Real(0.033));
    const Real dt = Real(0.033);
    assert((st.pos - (p + v * dt + Real(0.5) * a * dt * dt)).norm() < Real(1e-4));
    assert((st.vel - (v + a * dt)).norm() < Real(1e-4));
    assert((st.accel - a).norm() < Real(1e-6));

    // Clamp excessive latency to max_latency_sec (0.20s) and negative to 0.
    const auto st_hi = propagate_target_state(p, v, &a, Real(5.0), Real(0.20));
    const Real dt_max = Real(0.20);
    assert((st_hi.pos - (p + v * dt_max + Real(0.5) * a * dt_max * dt_max)).norm() < Real(1e-4));
    const auto st_lo = propagate_target_state(p, v, nullptr, Real(-1.0));
    assert((st_lo.pos - p).norm() < Real(1e-6));
    assert(st_lo.accel.norm() < Real(1e-6));
}

void test_ogl_singer_fov_terminal_stability_and_singer_decay() {
    const Real a_max = Real(14.0 * 9.81);
    GuidanceController3DCore ctrl(Real(4.2), a_max, Real(1.2), Real(6.0), Real(0.25), Real(-6.0));
    OglSingerFovParams params{};
    params.autopilot_tau = Real(0.055);
    params.t_go_min = Real(0.12);
    params.max_gain_mult = Real(1.85);
    params.singer_tau_m = Real(0.32);
    params.fov_half_angle_rad = Real(80.0 * 3.14159265358979323846 / 180.0);
    params.fov_deadzone_ratio = Real(0.80);
    params.fov_barrier_gain = Real(0.75);
    params.closing_floor_ratio = Real(0.50);
    ctrl.set_ogl_params(params);

    // Very small t_go / distance must remain finite and bounded (no 0/0 cancellation).
    PursuitResult pr{};
    assert(ctrl.compute_pursuit_accel(
        Vec3r::Zero(), Vec3r(Real(0.0), Real(0.0), Real(-60.0)),
        Vec3r(Real(0.3), Real(0.1), Real(-0.4)), Vec3r(Real(10.0), Real(0.0), Real(30.0)),
        nullptr, GuidanceMode::OglSingerFov, pr) == GuidanceStatus::Ok);
    assert(pr.a_cmd.allFinite() && pr.a_cmd.norm() <= a_max + Real(1e-3));

    // Singer decay: larger tau_m keeps more target acceleration feedforward than smaller tau_m.
    const Vec3r p_self(Real(0.0), Real(0.0), Real(0.0));
    const Vec3r v_self(Real(0.0), Real(0.0), Real(-60.0));
    const Vec3r p_tgt(Real(0.0), Real(0.0), Real(-45.0));
    const Vec3r v_tgt(Real(0.0), Real(0.0), Real(30.0));
    const Vec3r a_tgt(Real(30.0), Real(0.0), Real(0.0));

    params.singer_tau_m = Real(0.10);
    ctrl.set_ogl_params(params);
    PursuitResult pr_fast{};
    assert(ctrl.compute_pursuit_accel(p_self, v_self, p_tgt, v_tgt, &a_tgt, GuidanceMode::OglSingerFov, pr_fast) == GuidanceStatus::Ok);

    params.singer_tau_m = Real(2.0);
    ctrl.set_ogl_params(params);
    PursuitResult pr_slow{};
    assert(ctrl.compute_pursuit_accel(p_self, v_self, p_tgt, v_tgt, &a_tgt, GuidanceMode::OglSingerFov, pr_slow) == GuidanceStatus::Ok);
    assert(pr_slow.a_cmd.x() > pr_fast.a_cmd.x() + Real(1.0));
}

void test_ogl_fov_deadzone_collinear_and_fallbacks() {
    const Real a_max = Real(14.0 * 9.81);
    GuidanceController3DCore ctrl(Real(4.2), a_max, Real(1.2), Real(6.0), Real(0.25), Real(-6.0));
    OglSingerFovParams params{};
    ctrl.set_ogl_params(params);

    const Vec3r a_zero = Vec3r::Zero();
    const Vec3r u_cam(Real(0.0), Real(0.0), Real(-1.0));

    // Inside 80% deadzone (60 deg <= 64 deg): zero barrier interference.
    const Real th_in = Real(60.0 * 3.14159265358979323846 / 180.0);
    const Vec3r u_in(std::sin(th_in), Real(0.0), -std::cos(th_in));
    assert(ctrl.apply_fov_barrier(a_zero, u_in, u_cam).norm() < Real(1e-6));

    // Beyond 80% deadzone (76 deg > 64 deg): pulls toward target (+X direction).
    const Real th_out = Real(76.0 * 3.14159265358979323846 / 180.0);
    const Vec3r u_out(std::sin(th_out), Real(0.0), -std::cos(th_out));
    const Vec3r a_pulled = ctrl.apply_fov_barrier(a_zero, u_out, u_cam);
    assert(a_pulled.allFinite() && a_pulled.x() > Real(10.0));

    // Guard 1: collinear 180 deg behind camera (norm_sq < 1e-8) -> no NaN, returns a_base.
    const Vec3r u_back(Real(0.0), Real(0.0), Real(1.0));
    const Vec3r a_base(Real(3.0), Real(-2.0), Real(0.0));
    const Vec3r a_collinear = ctrl.apply_fov_barrier(a_base, u_back, u_cam);
    assert(a_collinear.allFinite());
    assert((a_collinear - a_base).norm() < Real(1e-5));

    // Guard 2: self_boresight == nullptr && ||v_m|| < 1e-3 falls back to u_r; self_accel == nullptr -> a_{m,perp} = 0.
    PursuitResult pr_stop{};
    assert(ctrl.compute_pursuit_accel(
        Vec3r::Zero(), Vec3r::Zero(),
        Vec3r(Real(10.0), Real(2.0), Real(-20.0)), Vec3r(Real(0.0), Real(5.0), Real(10.0)),
        nullptr, GuidanceMode::OglSingerFov, pr_stop, nullptr, nullptr) == GuidanceStatus::Ok);
    assert(pr_stop.a_cmd.allFinite());
    assert(pr_stop.a_cmd.norm() <= a_max + Real(1e-3));
}

void print_ogl_cross_validation_cases() {
    const Real a_max = Real(14.0 * 9.81);
    GuidanceController3DCore ctrl(Real(4.2), a_max, Real(1.2), Real(6.0), Real(0.25), Real(-6.0));
    OglSingerFovParams params{};
    ctrl.set_ogl_params(params);

    // Case 1: Nominal maneuvering engagement (inside deadzone)
    const Vec3r p_m1(Real(0.0), Real(12.0), Real(0.0));
    const Vec3r v_m1(Real(2.0), Real(4.0), Real(-59.8));
    const Vec3r a_m1(Real(10.0), Real(-8.0), Real(0.0));
    const Vec3r p_d1(Real(4.5), Real(18.0), Real(-28.0));
    const Vec3r v_d1(Real(-14.0), Real(5.0), Real(28.0));
    const Vec3r a_d1(Real(22.0), Real(-12.0), Real(3.0));
    const auto prop1 = propagate_target_state(p_d1, v_d1, &a_d1, Real(0.033));
    PursuitResult pr1{};
    assert(ctrl.compute_pursuit_accel(p_m1, v_m1, prop1.pos, prop1.vel, &prop1.accel,
        GuidanceMode::OglSingerFov, pr1, &a_m1, nullptr) == GuidanceStatus::Ok);
    std::printf("OGL_XVAL1 %.7f %.7f %.7f\n",
                static_cast<double>(pr1.a_cmd.x()), static_cast<double>(pr1.a_cmd.y()), static_cast<double>(pr1.a_cmd.z()));

    // Case 2: Near FOV edge (75 deg off boresight) with explicit boresight & self_accel
    const Vec3r v_m2(Real(0.0), Real(0.0), Real(-60.0));
    const Vec3r bore2(Real(0.0), Real(0.0), Real(-1.0));
    const Vec3r p_t2(Real(14.4888874), Real(0.0), Real(-3.8822857)); // ~75 deg off -Z, 15m
    const Vec3r v_t2(Real(12.0), Real(-3.0), Real(10.0));
    const Vec3r a_t2(Real(-8.0), Real(5.0), Real(0.0));
    const Vec3r a_m2(Real(-25.0), Real(4.0), Real(0.0));
    PursuitResult pr2{};
    assert(ctrl.compute_pursuit_accel(Vec3r::Zero(), v_m2, p_t2, v_t2, &a_t2,
        GuidanceMode::OglSingerFov, pr2, &a_m2, &bore2) == GuidanceStatus::Ok);
    std::printf("OGL_XVAL2 %.7f %.7f %.7f\n",
                static_cast<double>(pr2.a_cmd.x()), static_cast<double>(pr2.a_cmd.y()), static_cast<double>(pr2.a_cmd.z()));

    // Case 3: Collinear 180 deg behind boresight
    const Vec3r p_t3(Real(0.0), Real(0.0), Real(10.0));
    const Vec3r v_t3(Real(0.0), Real(0.0), Real(-10.0));
    PursuitResult pr3{};
    assert(ctrl.compute_pursuit_accel(Vec3r::Zero(), v_m2, p_t3, v_t3, nullptr,
        GuidanceMode::OglSingerFov, pr3, nullptr, &bore2) == GuidanceStatus::Ok);
    std::printf("OGL_XVAL3 %.7f %.7f %.7f\n",
                static_cast<double>(pr3.a_cmd.x()), static_cast<double>(pr3.a_cmd.y()), static_cast<double>(pr3.a_cmd.z()));
}

void test_ogl_singer_fov_rl_finite_and_bounded() {
    const Real a_max = Real(14.0 * 9.81);
    GuidanceController3DCore ctrl(Real(4.2), a_max, Real(1.2), Real(6.0), Real(0.25), Real(-6.0));
    OglSingerFovParams params{};
    ctrl.set_ogl_params(params);

    const Vec3r p_m(Real(0.0), Real(12.0), Real(0.0));
    const Vec3r v_m(Real(2.0), Real(4.0), Real(-59.8));
    const Vec3r a_m(Real(10.0), Real(-8.0), Real(0.0));
    const Vec3r p_t(Real(4.5), Real(18.0), Real(-28.0));
    const Vec3r v_t(Real(-14.0), Real(5.0), Real(28.0));
    const Vec3r a_t(Real(22.0), Real(-12.0), Real(3.0));
    PursuitResult pr_rl{};
    assert(ctrl.compute_pursuit_accel(p_m, v_m, p_t, v_t, &a_t,
        GuidanceMode::OglSingerFovRL, pr_rl, &a_m, nullptr) == GuidanceStatus::Ok);
    assert(pr_rl.a_cmd.allFinite());
    assert(pr_rl.a_cmd.norm() <= a_max + Real(1e-3));
}

} // namespace

int main() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    Eigen::internal::set_is_malloc_allowed(false);
#endif
    test_guidance_vector_png_and_tpng_match_finite();
    test_guidance_invalid_mode_returns_error();
    test_guidance_zero_distance_and_hover_attitude();
    test_se23_exp_log_roundtrip();
    test_inekf_constant_velocity_convergence();
    test_inekf_small_angle_and_zero_width();
    test_ocsort_tracks_single_and_multiple_targets();
    test_ocsort_applies_external_affine();
    test_ocsort_pool_exhaustion();
    test_ocsort_ring_buffer_wraparound_and_oru();
    test_propagate_target_state_2nd_order_and_clamp();
    test_ogl_singer_fov_terminal_stability_and_singer_decay();
    test_ogl_fov_deadzone_collinear_and_fallbacks();
    test_ogl_singer_fov_rl_finite_and_bounded();
    print_parity_sample();
    print_ogl_cross_validation_cases();
    std::printf("PASS guidance_core all (%s)\n", std::is_same_v<Real, float> ? "float" : "double");
    return 0;
}
