#pragma once

#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>

namespace guidance::core {

#if defined(AEROKIT_REAL_DOUBLE) || defined(GUIDANCE_REAL_DOUBLE)
using Real = double;
#else
using Real = float;
#endif

using Vec2r = Eigen::Matrix<Real, 2, 1>;
using Vec3r = Eigen::Matrix<Real, 3, 1>;
using Vec4r = Eigen::Matrix<Real, 4, 1>;
using Vec8r = Eigen::Matrix<Real, 8, 1>;
using Vec9r = Eigen::Matrix<Real, 9, 1>;

using Mat2r = Eigen::Matrix<Real, 2, 2>;
using Mat3r = Eigen::Matrix<Real, 3, 3>;
using Mat4r = Eigen::Matrix<Real, 4, 4>;
using Mat5r = Eigen::Matrix<Real, 5, 5>;
using Mat8r = Eigen::Matrix<Real, 8, 8>;
using Mat9r = Eigen::Matrix<Real, 9, 9>;

using Mat4x8r = Eigen::Matrix<Real, 4, 8>;
using Mat8x4r = Eigen::Matrix<Real, 8, 4>;
using Mat4x9r = Eigen::Matrix<Real, 4, 9>;
using Mat9x4r = Eigen::Matrix<Real, 9, 4>;

inline constexpr std::size_t kMaxTracks = 16;
inline constexpr std::size_t kMaxDetections = 16;
// 8-frame history keeps OCSORTCore static snapshot pool within ~40 KB in float.
inline constexpr std::size_t kMaxObsHistory = 8;

enum class GuidanceStatus : std::uint8_t {
    Ok = 0,
    InvalidMode = 1,
    PoolFull = 2,
    InvalidInput = 3
};

enum class GuidanceMode : std::uint8_t {
    VectorPNG = 0,
    TPNG = 1,
    OglSingerFov = 2,
    OglSingerFovRL = 3
};

struct Detection2DCore {
    Real cx = Real(0);
    Real cy = Real(0);
    Real w = Real(0);
    Real h = Real(0);
    Real score = Real(1);
    int class_id = 0;
};

struct TrackOutputCore {
    Real cx = Real(0);
    Real cy = Real(0);
    Real w = Real(0);
    Real h = Real(0);
    int track_id = 0;
    Real score = Real(1);
    int class_id = 0;
};

} // namespace guidance::core

namespace AeroKit::Core {
using ::guidance::core::Real;
using ::guidance::core::Vec3r;
using ::guidance::core::Mat3r;
using ::guidance::core::Vec2r;
using ::guidance::core::GuidanceStatus;
using ::guidance::core::GuidanceMode;
using ::guidance::core::Detection2DCore;
using ::guidance::core::TrackOutputCore;
using ::guidance::core::kMaxTracks;
using ::guidance::core::kMaxDetections;

using Vec3f = Eigen::Matrix<float, 3, 1>;
using Mat3f = Eigen::Matrix<float, 3, 3>;
using Vec3d = Eigen::Matrix<double, 3, 1>;
using Mat3d = Eigen::Matrix<double, 3, 3>;
static_assert(sizeof(float) == 4 && sizeof(double) == 8);
} // namespace AeroKit::Core
