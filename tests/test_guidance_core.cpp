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

} // namespace

int main() {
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
    print_parity_sample();
    std::printf("PASS guidance_core all (%s)\n", std::is_same_v<Real, float> ? "float" : "double");
    return 0;
}
