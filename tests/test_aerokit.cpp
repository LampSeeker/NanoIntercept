#include <aerokit/comm/uart_parser.hpp>
#include <aerokit/core/types.hpp>
#include <aerokit/estimation/inekf.hpp>
#include <aerokit/guidance/ogl_singer_fov.hpp>
#include <aerokit/tracking/ocsort.hpp>

#include <cassert>
#include <type_traits>

#if defined(NDEBUG) || defined(EIGEN_NO_DEBUG) || !defined(EIGEN_RUNTIME_NO_MALLOC)
#error AeroKit verification requires assertions and Eigen runtime allocation checks
#endif

using namespace AeroKit;

template<class T>
concept ExposesTracks = requires(T t) { t.tracks; };

template<class T>
concept ExposesCovariance = requires(T t) { t.P; };

static_assert(!ExposesTracks<Tracking::OCSORTCore>);
static_assert(!ExposesCovariance<Estimation::TargetInEKFCore>);
static_assert(!std::is_copy_constructible_v<Tracking::OCSORTCore>);
static_assert(!std::is_copy_constructible_v<Estimation::TargetInEKFCore>);
static_assert(!std::is_move_constructible_v<Tracking::OCSORTCore>);
static_assert(!std::is_move_constructible_v<Estimation::TargetInEKFCore>);
static_assert(std::is_same_v<Core::Vec3f, Eigen::Vector3f>);
static_assert(std::is_same_v<Core::Mat3f, Eigen::Matrix3f>);
static_assert(std::is_same_v<Core::Vec3d, Eigen::Vector3d>);
static_assert(std::is_same_v<Core::Mat3d, Eigen::Matrix3d>);
static_assert(std::is_same_v<Core::Vec3r::Scalar, Core::Real>);
static_assert(std::is_same_v<Core::Mat3r::Scalar, Core::Real>);

int main() {
    Eigen::internal::set_is_malloc_allowed(false);
    Tracking::OCSORTCore tracker;
    Estimation::TargetInEKFCore filter;
    Guidance::GuidanceController3DCore controller;
    Comm::VisionUartParser parser;
    tracker.reset();
    filter.reset();
    parser.reset();
    assert(tracker.active_track_count() == 0);
    assert(controller.clip_accel(Core::Vec3r::Zero()).isZero());
    assert(!Eigen::internal::is_malloc_allowed());
}
