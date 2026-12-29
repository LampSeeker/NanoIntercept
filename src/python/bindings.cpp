#include <aerokit/comm/uart_parser.hpp>
#include <aerokit/comm/uart_protocol.hpp>
#include <aerokit/core/types.hpp>
#include <aerokit/estimation/inekf.hpp>
#include <aerokit/guidance/ogl_singer_fov.hpp>
#include <aerokit/tracking/ocsort.hpp>

#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;

namespace {

using AeroKit::Core::Detection2DCore;
using AeroKit::Core::GuidanceMode;
using AeroKit::Core::GuidanceStatus;
using AeroKit::Core::kMaxDetections;
using AeroKit::Core::kMaxTracks;
using AeroKit::Core::Mat3r;
using AeroKit::Core::Real;
using AeroKit::Core::TrackOutputCore;
using AeroKit::Core::Vec2r;
using AeroKit::Core::Vec3r;

struct ScopedNoEigenMalloc {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    bool prev = Eigen::internal::is_malloc_allowed();
    ScopedNoEigenMalloc() noexcept { Eigen::internal::set_is_malloc_allowed(false); }
    ~ScopedNoEigenMalloc() noexcept { Eigen::internal::set_is_malloc_allowed(prev); }
#endif
};

Real to_real(nb::handle h) {
    return static_cast<Real>(nb::cast<double>(h));
}

std::size_t seq_len(nb::handle h, const char* type_err) {
    const Py_ssize_t n = PyObject_Size(h.ptr());
    if (n < 0) {
        PyErr_Clear();
        throw nb::type_error(type_err);
    }
    return static_cast<std::size_t>(n);
}

Vec2r to_vec2(nb::handle h) {
    if (seq_len(h, "Expected a length-2 sequence or ndarray") != 2) {
        throw nb::value_error("Expected a length-2 vector");
    }
    return Vec2r(to_real(h[0]), to_real(h[1]));
}

Vec3r to_vec3(nb::handle h) {
    if (seq_len(h, "Expected a length-3 sequence or ndarray") != 3) {
        throw nb::value_error("Expected a length-3 vector");
    }
    return Vec3r(to_real(h[0]), to_real(h[1]), to_real(h[2]));
}

std::optional<Vec3r> to_opt_vec3(nb::handle h) {
    if (h.is_none()) {
        return std::nullopt;
    }
    return to_vec3(h);
}

Mat3r to_mat3(nb::handle h) {
    if (seq_len(h, "Expected a 3x3 sequence or ndarray") != 3) {
        throw nb::value_error("Expected a 3x3 matrix");
    }
    Mat3r m;
    for (int r = 0; r < 3; ++r) {
        nb::object row = nb::borrow<nb::object>(h[r]);
        if (seq_len(row, "Expected a 3x3 sequence or ndarray") != 3) {
            throw nb::value_error("Expected a 3x3 matrix");
        }
        for (int c = 0; c < 3; ++c) {
            m(r, c) = to_real(row[c]);
        }
    }
    return m;
}

std::optional<Mat3r> to_opt_mat3(nb::handle h) {
    if (h.is_none()) {
        return std::nullopt;
    }
    return to_mat3(h);
}

GuidanceMode to_guidance_mode(nb::handle h) {
    if (nb::isinstance<GuidanceMode>(h)) {
        return nb::cast<GuidanceMode>(h);
    }
    if (nb::isinstance<nb::int_>(h)) {
        const int v = nb::cast<int>(h);
        if (v < 0 || v >= 255) {
            return static_cast<GuidanceMode>(255);
        }
        return static_cast<GuidanceMode>(static_cast<std::uint8_t>(v));
    }
    if (nb::isinstance<nb::str>(h)) {
        const std::string s = nb::cast<std::string>(h);
        if (s == "vector_png") return GuidanceMode::VectorPNG;
        if (s == "tpng") return GuidanceMode::TPNG;
        if (s == "ogl_singer_fov") return GuidanceMode::OglSingerFov;
        if (s == "ogl_singer_fov_rl") return GuidanceMode::OglSingerFovRL;
        return static_cast<GuidanceMode>(255);
    }
    throw nb::type_error("Expected GuidanceMode, int, or mode string");
}

struct PyBufferGuard {
    Py_buffer view{};
    bool active = false;

    explicit PyBufferGuard(nb::handle h) {
        if (PyObject_GetBuffer(h.ptr(), &view, PyBUF_CONTIG_RO) != 0) {
            throw nb::python_error();
        }
        active = true;
    }

    ~PyBufferGuard() {
        if (active) {
            PyBuffer_Release(&view);
        }
    }

    PyBufferGuard(const PyBufferGuard&) = delete;
    PyBufferGuard& operator=(const PyBufferGuard&) = delete;

    const std::uint8_t* data() const noexcept {
        return static_cast<const std::uint8_t*>(view.buf);
    }
    std::size_t size() const noexcept {
        return static_cast<std::size_t>(view.len);
    }
};

} // namespace

NB_MODULE(_aerokit, m) {
    m.doc() = "AeroKit C++20 zero-heap GNC SDK bindings";

    m.attr("MAX_TRACKS") = kMaxTracks;
    m.attr("MAX_DETECTIONS") = kMaxDetections;
    m.attr("VISION_MAX_PACKET_BYTES") = AeroKit::Comm::kVisionMaxPacketBytes;
    m.attr("REAL_DTYPE") = std::is_same_v<Real, double> ? "float64" : "float32";

    m.def("is_eigen_no_malloc_compiled", []() -> bool {
#ifdef EIGEN_RUNTIME_NO_MALLOC
        return true;
#else
        return false;
#endif
    });

    nb::enum_<GuidanceStatus>(m, "GuidanceStatus")
        .value("Ok", GuidanceStatus::Ok)
        .value("InvalidMode", GuidanceStatus::InvalidMode)
        .value("PoolFull", GuidanceStatus::PoolFull)
        .value("InvalidInput", GuidanceStatus::InvalidInput);

    nb::enum_<GuidanceMode>(m, "GuidanceMode")
        .value("VectorPNG", GuidanceMode::VectorPNG)
        .value("TPNG", GuidanceMode::TPNG)
        .value("OglSingerFov", GuidanceMode::OglSingerFov)
        .value("OglSingerFovRL", GuidanceMode::OglSingerFovRL);

    nb::class_<Detection2DCore>(m, "Detection2DCore")
        .def(
            "__init__",
            [](Detection2DCore* self, Real cx, Real cy, Real w, Real h, Real score, int class_id) {
                new (self) Detection2DCore{cx, cy, w, h, score, class_id};
            },
            "cx"_a = Real(0),
            "cy"_a = Real(0),
            "w"_a = Real(0),
            "h"_a = Real(0),
            "score"_a = Real(1),
            "class_id"_a = 0
        )
        .def_rw("cx", &Detection2DCore::cx)
        .def_rw("cy", &Detection2DCore::cy)
        .def_rw("w", &Detection2DCore::w)
        .def_rw("h", &Detection2DCore::h)
        .def_rw("score", &Detection2DCore::score)
        .def_rw("class_id", &Detection2DCore::class_id);

    nb::class_<TrackOutputCore>(m, "TrackOutputCore")
        .def(
            "__init__",
            [](TrackOutputCore* self, Real cx, Real cy, Real w, Real h, int track_id, Real score, int class_id) {
                new (self) TrackOutputCore{cx, cy, w, h, track_id, score, class_id};
            },
            "cx"_a = Real(0),
            "cy"_a = Real(0),
            "w"_a = Real(0),
            "h"_a = Real(0),
            "track_id"_a = 0,
            "score"_a = Real(1),
            "class_id"_a = 0
        )
        .def_rw("cx", &TrackOutputCore::cx)
        .def_rw("cy", &TrackOutputCore::cy)
        .def_rw("w", &TrackOutputCore::w)
        .def_rw("h", &TrackOutputCore::h)
        .def_rw("track_id", &TrackOutputCore::track_id)
        .def_rw("score", &TrackOutputCore::score)
        .def_rw("class_id", &TrackOutputCore::class_id);

    // Module 2: Tracking (OCSORTCore)
    nb::class_<AeroKit::Tracking::OCSORTCore>(m, "OCSORTCore")
        .def(
            nb::init<Real, Real, int, int>(),
            "iou_threshold"_a = Real(0.2),
            "lambda_ocm"_a = Real(0.2),
            "max_age"_a = 30,
            "min_hits"_a = 1
        )
        .def("reset", [](AeroKit::Tracking::OCSORTCore& self) {
            ScopedNoEigenMalloc guard;
            self.reset();
        })
        .def("active_track_count", [](const AeroKit::Tracking::OCSORTCore& self) {
            ScopedNoEigenMalloc guard;
            return self.active_track_count();
        })
        .def(
            "update",
            [](AeroKit::Tracking::OCSORTCore& self,
               const std::vector<Detection2DCore>& detections,
               nb::handle affine_3x3) {
                const auto aff = to_opt_mat3(affine_3x3);
                std::array<Detection2DCore, kMaxDetections> det_buf{};
                const std::size_t n_in = std::min(detections.size(), kMaxDetections);
                for (std::size_t i = 0; i < n_in; ++i) {
                    det_buf[i] = detections[i];
                }
                std::array<TrackOutputCore, kMaxTracks> out_buf{};
                std::size_t n_out = 0;
                {
                    ScopedNoEigenMalloc guard;
                    n_out = self.update(
                        std::span<const Detection2DCore>(det_buf.data(), n_in),
                        out_buf,
                        aff ? &(*aff) : nullptr
                    );
                }
                return std::vector<TrackOutputCore>(out_buf.begin(), out_buf.begin() + n_out);
            },
            "detections"_a,
            "affine_3x3"_a = nb::none()
        )
        .def(
            "update_array",
            [](AeroKit::Tracking::OCSORTCore& self, nb::handle detections, nb::handle affine_3x3) {
                const auto aff = to_opt_mat3(affine_3x3);
                std::array<Detection2DCore, kMaxDetections> det_buf{};
                std::size_t n_in = 0;

                if (nb::isinstance<nb::ndarray<>>(detections)) {
                    auto arr = nb::cast<nb::ndarray<nb::ro>>(detections);
                    if (arr.size() == 0) {
                        if (arr.ndim() == 2 && arr.shape(1) < 4) {
                            throw nb::value_error("Expected detections with >= 4 columns [cx, cy, w, h]");
                        }
                        n_in = 0;
                    } else if (arr.ndim() == 1) {
                        if (arr.shape(0) < 4) {
                            throw nb::value_error("Expected 1D detection with >= 4 values [cx, cy, w, h]");
                        }
                        n_in = 1;
                        det_buf[0].cx = to_real(detections[0]);
                        det_buf[0].cy = to_real(detections[1]);
                        det_buf[0].w = to_real(detections[2]);
                        det_buf[0].h = to_real(detections[3]);
                        det_buf[0].score = (arr.shape(0) >= 5) ? to_real(detections[4]) : Real(1);
                        det_buf[0].class_id = (arr.shape(0) >= 6) ? nb::cast<int>(detections[5]) : 0;
                    } else if (arr.ndim() == 2) {
                        const std::size_t cols = arr.shape(1);
                        if (cols < 4) {
                            throw nb::value_error("Expected detections with >= 4 columns [cx, cy, w, h]");
                        }
                        n_in = std::min<std::size_t>(arr.shape(0), kMaxDetections);
                        for (std::size_t i = 0; i < n_in; ++i) {
                            nb::object row = nb::borrow<nb::object>(detections[i]);
                            det_buf[i].cx = to_real(row[0]);
                            det_buf[i].cy = to_real(row[1]);
                            det_buf[i].w = to_real(row[2]);
                            det_buf[i].h = to_real(row[3]);
                            det_buf[i].score = (cols >= 5) ? to_real(row[4]) : Real(1);
                            det_buf[i].class_id = (cols >= 6) ? static_cast<int>(nb::cast<double>(row[5])) : 0;
                        }
                    } else {
                        throw nb::value_error("Expected 1D or 2D detections array");
                    }
                } else {
                    const std::size_t rows = nb::len(detections);
                    n_in = std::min<std::size_t>(rows, kMaxDetections);
                    for (std::size_t i = 0; i < n_in; ++i) {
                        nb::object row = nb::borrow<nb::object>(detections[i]);
                        const std::size_t cols = nb::len(row);
                        if (cols < 4) {
                            throw nb::value_error("Expected detections with >= 4 columns [cx, cy, w, h]");
                        }
                        det_buf[i].cx = to_real(row[0]);
                        det_buf[i].cy = to_real(row[1]);
                        det_buf[i].w = to_real(row[2]);
                        det_buf[i].h = to_real(row[3]);
                        det_buf[i].score = (cols >= 5) ? to_real(row[4]) : Real(1);
                        det_buf[i].class_id = (cols >= 6) ? static_cast<int>(nb::cast<double>(row[5])) : 0;
                    }
                }

                std::array<TrackOutputCore, kMaxTracks> out_buf{};
                std::size_t n_out = 0;
                {
                    ScopedNoEigenMalloc guard;
                    n_out = self.update(
                        std::span<const Detection2DCore>(det_buf.data(), n_in),
                        out_buf,
                        aff ? &(*aff) : nullptr
                    );
                }

                double* raw = new double[std::max<std::size_t>(n_out * 7, 1)];
                for (std::size_t i = 0; i < n_out; ++i) {
                    raw[i * 7 + 0] = static_cast<double>(out_buf[i].cx);
                    raw[i * 7 + 1] = static_cast<double>(out_buf[i].cy);
                    raw[i * 7 + 2] = static_cast<double>(out_buf[i].w);
                    raw[i * 7 + 3] = static_cast<double>(out_buf[i].h);
                    raw[i * 7 + 4] = static_cast<double>(out_buf[i].track_id);
                    raw[i * 7 + 5] = static_cast<double>(out_buf[i].score);
                    raw[i * 7 + 6] = static_cast<double>(out_buf[i].class_id);
                }
                nb::capsule owner(raw, [](void* p) noexcept { delete[] static_cast<double*>(p); });
                return nb::ndarray<nb::numpy, double, nb::shape<-1, 7>>(raw, {n_out, 7}, owner);
            },
            "detections"_a,
            "affine_3x3"_a = nb::none()
        );

    // Module 3: Estimation (TargetInEKFCore)
    nb::class_<AeroKit::Estimation::TargetInEKFCore>(m, "TargetInEKFCore")
        .def(
            "__init__",
            [](AeroKit::Estimation::TargetInEKFCore* self,
               Real fx,
               Real fy,
               Real cx,
               Real cy,
               Real target_real_width,
               nb::handle cam_to_body_rot) {
                const auto r_cb = to_opt_mat3(cam_to_body_rot);
                ScopedNoEigenMalloc guard;
                new (self) AeroKit::Estimation::TargetInEKFCore(
                    fx, fy, cx, cy, target_real_width, r_cb ? &(*r_cb) : nullptr
                );
            },
            "fx"_a = Real(600.0),
            "fy"_a = Real(600.0),
            "cx"_a = Real(320.0),
            "cy"_a = Real(240.0),
            "target_real_width"_a = Real(0.45),
            "cam_to_body_rot"_a = nb::none()
        )
        .def("reset", [](AeroKit::Estimation::TargetInEKFCore& self) {
            ScopedNoEigenMalloc guard;
            self.reset();
        })
        .def(
            "predict",
            [](AeroKit::Estimation::TargetInEKFCore& self, Real dt) {
                ScopedNoEigenMalloc guard;
                self.predict(dt);
            },
            "dt"_a
        )
        .def(
            "pixel_to_world_bearing_and_depth",
            [](const AeroKit::Estimation::TargetInEKFCore& self,
               nb::handle uv,
               Real w_px,
               nb::handle self_rot_world,
               nb::handle omega_self,
               Real shutter_dt) {
                const Vec2r uv_v = to_vec2(uv);
                const Mat3r r_w = to_mat3(self_rot_world);
                const auto om = to_opt_vec3(omega_self);
                Vec3r bearing = Vec3r::Zero();
                Real depth = Real(0);
                {
                    ScopedNoEigenMalloc guard;
                    self.pixel_to_world_bearing_and_depth(
                        uv_v, w_px, r_w, om ? &(*om) : nullptr, shutter_dt, bearing, depth
                    );
                }
                return std::make_pair(bearing, static_cast<double>(depth));
            },
            "uv"_a,
            "w_px"_a,
            "self_rot_world"_a,
            "omega_self"_a = nb::none(),
            "shutter_dt"_a = Real(0.0)
        )
        .def(
            "update",
            [](AeroKit::Estimation::TargetInEKFCore& self,
               nb::handle uv,
               Real w_px,
               nb::handle self_pos_world,
               nb::handle self_rot_world,
               Real dt,
               Real latency_sec,
               nb::handle omega_self,
               Real shutter_dt,
               nb::handle target_accel_est) {
                const Vec2r uv_v = to_vec2(uv);
                const Vec3r p_w = to_vec3(self_pos_world);
                const Mat3r r_w = to_mat3(self_rot_world);
                const auto om = to_opt_vec3(omega_self);
                const auto acc = to_opt_vec3(target_accel_est);
                Vec3r future_pos = Vec3r::Zero();
                Vec3r vel = Vec3r::Zero();
                {
                    ScopedNoEigenMalloc guard;
                    self.update(
                        uv_v,
                        w_px,
                        p_w,
                        r_w,
                        dt,
                        latency_sec,
                        om ? &(*om) : nullptr,
                        shutter_dt,
                        acc ? &(*acc) : nullptr,
                        future_pos,
                        vel
                    );
                }
                return std::make_pair(future_pos, vel);
            },
            "uv"_a,
            "w_px"_a,
            "self_pos_world"_a,
            "self_rot_world"_a,
            "dt"_a = Real(0.02),
            "latency_sec"_a = Real(0.035),
            "omega_self"_a = nb::none(),
            "shutter_dt"_a = Real(0.0),
            "target_accel_est"_a = nb::none()
        );

    // Module 4: Guidance (GuidanceController3DCore + OGL_SINGER_FOV)
    using AeroKit::Guidance::AttitudeResult;
    using AeroKit::Guidance::GuidanceController3DCore;
    using AeroKit::Guidance::OglSingerFovParams;
    using AeroKit::Guidance::propagate_target_state;
    using AeroKit::Guidance::PropagatedTargetState;
    using AeroKit::Guidance::PursuitResult;

    nb::class_<PursuitResult>(m, "PursuitResult")
        .def(nb::init<>())
        .def_rw("a_cmd", &PursuitResult::a_cmd)
        .def_rw("omega_los", &PursuitResult::omega_los)
        .def_rw("v_closing", &PursuitResult::v_closing);

    nb::class_<AttitudeResult>(m, "AttitudeResult")
        .def(nb::init<>())
        .def_rw("thrust_des", &AttitudeResult::thrust_des)
        .def_rw("omega_des", &AttitudeResult::omega_des)
        .def_rw("r_des", &AttitudeResult::r_des);

    nb::class_<PropagatedTargetState>(m, "PropagatedTargetState")
        .def(nb::init<>())
        .def_rw("pos", &PropagatedTargetState::pos)
        .def_rw("vel", &PropagatedTargetState::vel)
        .def_rw("accel", &PropagatedTargetState::accel);

    nb::class_<OglSingerFovParams>(m, "OglSingerFovParams")
        .def(nb::init<>())
        .def_rw("autopilot_tau", &OglSingerFovParams::autopilot_tau)
        .def_rw("t_go_min", &OglSingerFovParams::t_go_min)
        .def_rw("max_gain_mult", &OglSingerFovParams::max_gain_mult)
        .def_rw("singer_tau_m", &OglSingerFovParams::singer_tau_m)
        .def_rw("fov_half_angle_rad", &OglSingerFovParams::fov_half_angle_rad)
        .def_rw("fov_deadzone_ratio", &OglSingerFovParams::fov_deadzone_ratio)
        .def_rw("fov_barrier_gain", &OglSingerFovParams::fov_barrier_gain)
        .def_rw("closing_floor_ratio", &OglSingerFovParams::closing_floor_ratio);

    m.def(
        "propagate_target_state",
        [](nb::handle det_pos,
           nb::handle det_vel,
           nb::handle det_accel,
           Real latency_sec,
           Real max_latency_sec) {
            const Vec3r p = to_vec3(det_pos);
            const Vec3r v = to_vec3(det_vel);
            const auto a = to_opt_vec3(det_accel);
            ScopedNoEigenMalloc guard;
            return propagate_target_state(p, v, a ? &(*a) : nullptr, latency_sec, max_latency_sec);
        },
        "det_pos"_a,
        "det_vel"_a,
        "det_accel"_a = nb::none(),
        "latency_sec"_a = Real(0.0),
        "max_latency_sec"_a = Real(0.20)
    );

    nb::class_<GuidanceController3DCore>(m, "GuidanceController3DCore")
        .def(
            nb::init<Real, Real, Real, Real, Real, Real>(),
            "nav_constant"_a = Real(4.0),
            "max_accel"_a = Real(15.0),
            "mass_kg"_a = Real(1.2),
            "attitude_kp"_a = Real(6.0),
            "min_effective_range"_a = Real(3.0),
            "min_vertical_accel"_a = Real(-6.0)
        )
        .def("set_ogl_params", &GuidanceController3DCore::set_ogl_params, "params"_a)
        .def("ogl_params", &GuidanceController3DCore::ogl_params)
        .def(
            "clip_accel",
            [](const GuidanceController3DCore& self, nb::handle a_cmd) {
                const Vec3r a = to_vec3(a_cmd);
                ScopedNoEigenMalloc guard;
                return self.clip_accel(a);
            },
            "a_cmd"_a
        )
        .def(
            "apply_fov_barrier",
            [](const GuidanceController3DCore& self, nb::handle a_base, nb::handle u_r, nb::handle u_cam) {
                const Vec3r ab = to_vec3(a_base);
                const Vec3r ur = to_vec3(u_r);
                const Vec3r uc = to_vec3(u_cam);
                ScopedNoEigenMalloc guard;
                return self.apply_fov_barrier(ab, ur, uc);
            },
            "a_base"_a,
            "u_r"_a,
            "u_cam"_a
        )
        .def(
            "try_compute_pursuit_accel",
            [](const GuidanceController3DCore& self,
               nb::handle self_pos,
               nb::handle self_vel,
               nb::handle target_pos,
               nb::handle target_vel,
               nb::handle target_accel,
               nb::handle mode,
               nb::handle self_accel,
               nb::handle self_boresight) {
                const Vec3r ps = to_vec3(self_pos);
                const Vec3r vs = to_vec3(self_vel);
                const Vec3r pt = to_vec3(target_pos);
                const Vec3r vt = to_vec3(target_vel);
                const auto at = to_opt_vec3(target_accel);
                const auto as = to_opt_vec3(self_accel);
                const auto sb = to_opt_vec3(self_boresight);
                const GuidanceMode gm = to_guidance_mode(mode);
                PursuitResult out{};
                GuidanceStatus st;
                {
                    ScopedNoEigenMalloc guard;
                    st = self.compute_pursuit_accel(
                        ps,
                        vs,
                        pt,
                        vt,
                        at ? &(*at) : nullptr,
                        gm,
                        out,
                        as ? &(*as) : nullptr,
                        sb ? &(*sb) : nullptr
                    );
                }
                return std::make_pair(st, out);
            },
            "self_pos"_a,
            "self_vel"_a,
            "target_pos"_a,
            "target_vel"_a,
            "target_accel"_a = nb::none(),
            "mode"_a = GuidanceMode::VectorPNG,
            "self_accel"_a = nb::none(),
            "self_boresight"_a = nb::none()
        )
        .def(
            "compute_pursuit_accel",
            [](const GuidanceController3DCore& self,
               nb::handle self_pos,
               nb::handle self_vel,
               nb::handle target_pos,
               nb::handle target_vel,
               nb::handle target_accel,
               nb::handle mode,
               nb::handle self_accel,
               nb::handle self_boresight) {
                const Vec3r ps = to_vec3(self_pos);
                const Vec3r vs = to_vec3(self_vel);
                const Vec3r pt = to_vec3(target_pos);
                const Vec3r vt = to_vec3(target_vel);
                const auto at = to_opt_vec3(target_accel);
                const auto as = to_opt_vec3(self_accel);
                const auto sb = to_opt_vec3(self_boresight);
                const GuidanceMode gm = to_guidance_mode(mode);
                PursuitResult out{};
                GuidanceStatus st;
                {
                    ScopedNoEigenMalloc guard;
                    st = self.compute_pursuit_accel(
                        ps,
                        vs,
                        pt,
                        vt,
                        at ? &(*at) : nullptr,
                        gm,
                        out,
                        as ? &(*as) : nullptr,
                        sb ? &(*sb) : nullptr
                    );
                }
                if (st != GuidanceStatus::Ok) {
                    throw nb::value_error("GuidanceController3DCore.compute_pursuit_accel failed: invalid mode or input");
                }
                return out;
            },
            "self_pos"_a,
            "self_vel"_a,
            "target_pos"_a,
            "target_vel"_a,
            "target_accel"_a = nb::none(),
            "mode"_a = GuidanceMode::VectorPNG,
            "self_accel"_a = nb::none(),
            "self_boresight"_a = nb::none()
        )
        .def_static(
            "compute_range_free_los_rate",
            [](nb::handle bearing_world, nb::handle apparent_bearing_rate_world, nb::handle omega_self_world) {
                const Vec3r bw = to_vec3(bearing_world);
                const Vec3r bdot = to_vec3(apparent_bearing_rate_world);
                const auto om = to_opt_vec3(omega_self_world);
                ScopedNoEigenMalloc guard;
                return GuidanceController3DCore::compute_range_free_los_rate(
                    bw, bdot, om ? &(*om) : nullptr
                );
            },
            "bearing_world"_a,
            "apparent_bearing_rate_world"_a,
            "omega_self_world"_a = nb::none()
        )
        .def(
            "compute_range_free_pursuit_accel",
            [](const GuidanceController3DCore& self,
               nb::handle bearing_world,
               nb::handle apparent_bearing_rate_world,
               nb::handle omega_self_world,
               nb::handle self_vel,
               Real assumed_closing_speed) {
                const Vec3r bw = to_vec3(bearing_world);
                const Vec3r bdot = to_vec3(apparent_bearing_rate_world);
                const auto om = to_opt_vec3(omega_self_world);
                const Vec3r vs = to_vec3(self_vel);
                ScopedNoEigenMalloc guard;
                return self.compute_range_free_pursuit_accel(
                    bw, bdot, om ? &(*om) : nullptr, vs, assumed_closing_speed
                );
            },
            "bearing_world"_a,
            "apparent_bearing_rate_world"_a,
            "omega_self_world"_a,
            "self_vel"_a,
            "assumed_closing_speed"_a = Real(30.0)
        )
        .def(
            "compute_collision_avoidance_accel",
            [](const GuidanceController3DCore& self,
               nb::handle self_pos,
               nb::handle self_vel,
               nb::handle obs_pos,
               nb::handle obs_vel,
               Real safe_radius) {
                const Vec3r ps = to_vec3(self_pos);
                const Vec3r vs = to_vec3(self_vel);
                const Vec3r po = to_vec3(obs_pos);
                const Vec3r vo = to_vec3(obs_vel);
                ScopedNoEigenMalloc guard;
                return self.compute_collision_avoidance_accel(ps, vs, po, vo, safe_radius);
            },
            "self_pos"_a,
            "self_vel"_a,
            "obs_pos"_a,
            "obs_vel"_a,
            "safe_radius"_a = Real(3.0)
        )
        .def(
            "accel_to_attitude_rates",
            [](const GuidanceController3DCore& self,
               nb::handle a_cmd,
               nb::handle self_rot_world,
               nb::handle target_los_vec) {
                const Vec3r a = to_vec3(a_cmd);
                const Mat3r r = to_mat3(self_rot_world);
                const Vec3r los = to_vec3(target_los_vec);
                ScopedNoEigenMalloc guard;
                return self.accel_to_attitude_rates(a, r, los);
            },
            "a_cmd"_a,
            "self_rot_world"_a,
            "target_los_vec"_a
        );

    // Module 5: Comm (VisionUartParser & wire protocol)
    using AeroKit::Comm::crc16_ccitt;
    using AeroKit::Comm::DetectionWire;
    using AeroKit::Comm::kVisionMaxDetections;
    using AeroKit::Comm::kVisionMaxPacketBytes;
    using AeroKit::Comm::ParsedDetectionFrame;
    using AeroKit::Comm::VisionUartParser;

    nb::class_<DetectionWire>(m, "DetectionWire")
        .def(
            "__init__",
            [](DetectionWire* self, float x, float y, float w, float h, float score, std::uint16_t class_id) {
                new (self) DetectionWire{x, y, w, h, score, class_id};
            },
            "x"_a = 0.0f,
            "y"_a = 0.0f,
            "w"_a = 0.0f,
            "h"_a = 0.0f,
            "score"_a = 0.0f,
            "class_id"_a = static_cast<std::uint16_t>(0)
        )
        .def_rw("x", &DetectionWire::x)
        .def_rw("y", &DetectionWire::y)
        .def_rw("w", &DetectionWire::w)
        .def_rw("h", &DetectionWire::h)
        .def_rw("score", &DetectionWire::score)
        .def_rw("class_id", &DetectionWire::class_id);

    nb::class_<ParsedDetectionFrame>(m, "ParsedDetectionFrame")
        .def(nb::init<>())
        .def_ro("frame_id", &ParsedDetectionFrame::frame_id)
        .def_ro("timestamp_ms", &ParsedDetectionFrame::timestamp_ms)
        .def_ro("count", &ParsedDetectionFrame::count)
        .def_prop_ro("detections", [](const ParsedDetectionFrame& self) {
            const std::size_t n = std::min(self.count, self.detections.size());
            return std::vector<Detection2DCore>(self.detections.begin(), self.detections.begin() + n);
        });

    nb::class_<VisionUartParser>(m, "VisionUartParser")
        .def(nb::init<>())
        .def("reset", &VisionUartParser::reset)
        .def("crc_errors", &VisionUartParser::crc_errors)
        .def("length_errors", &VisionUartParser::length_errors)
        .def(
            "feed_byte",
            [](VisionUartParser& self, int byte) -> std::optional<ParsedDetectionFrame> {
                if (byte < 0 || byte > 0xFF) {
                    throw nb::value_error("Byte value must be in 0..255");
                }
                ParsedDetectionFrame out{};
                bool ready = false;
                {
                    ScopedNoEigenMalloc guard;
                    ready = self.feed_byte(static_cast<std::uint8_t>(byte), out);
                }
                if (ready) {
                    return out;
                }
                return std::nullopt;
            },
            "byte"_a
        )
        .def(
            "feed_bytes",
            [](VisionUartParser& self, nb::handle data) {
                PyBufferGuard buf(data);
                std::vector<ParsedDetectionFrame> frames;
                ParsedDetectionFrame cur{};
                const std::uint8_t* ptr = buf.data();
                const std::size_t len = buf.size();
                for (std::size_t i = 0; i < len; ++i) {
                    bool ready = false;
                    {
                        ScopedNoEigenMalloc guard;
                        ready = self.feed_byte(ptr[i], cur);
                    }
                    if (ready) {
                        frames.push_back(cur);
                    }
                }
                return frames;
            },
            "data"_a
        );

    m.def(
        "crc16_ccitt",
        [](nb::handle data, std::uint16_t init) {
            PyBufferGuard buf(data);
            ScopedNoEigenMalloc guard;
            return crc16_ccitt(buf.data(), buf.size(), init);
        },
        "data"_a,
        "init"_a = static_cast<std::uint16_t>(0xFFFFu)
    );

    m.def(
        "encode_detection_packet",
        [](std::uint32_t frame_id, std::uint32_t timestamp_ms, const std::vector<DetectionWire>& dets) {
            if (dets.size() > kVisionMaxDetections) {
                throw nb::value_error("Detection count exceeds kVisionMaxDetections (16)");
            }
            std::array<std::uint8_t, kVisionMaxPacketBytes> buf{};
            std::size_t n = 0;
            {
                ScopedNoEigenMalloc guard;
                n = guidance::core::encode_detection_packet(
                    frame_id,
                    timestamp_ms,
                    dets.empty() ? nullptr : dets.data(),
                    dets.size(),
                    buf.data(),
                    buf.size()
                );
            }
            if (n == 0) {
                throw nb::value_error("Failed to encode detection packet");
            }
            return nb::bytes(reinterpret_cast<const char*>(buf.data()), n);
        },
        "frame_id"_a,
        "timestamp_ms"_a,
        "detections"_a
    );
}
