#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace collision {

using Vec3 = std::array<double, 3>;

struct ClosestApproach {
    double time_s;
    double distance_m;
};

inline double norm(const Vec3& vec) {
    return std::hypot(vec[0], vec[1], vec[2]);
}

inline ClosestApproach closest_approach(const Vec3& position, const Vec3& velocity,
                                       double horizon_s) {
    const double speed = norm(velocity);
    if (speed == 0.0 || horizon_s == 0.0) {
        return {0.0, norm(position)};
    }

    const Vec3 direction{velocity[0] / speed, velocity[1] / speed, velocity[2] / speed};
    const double projected_distance = position[0] * direction[0]
                                    + position[1] * direction[1]
                                    + position[2] * direction[2];
    const double time_s = std::max(0.0, std::min(-projected_distance / speed, horizon_s));
    const Vec3 separation{
        std::fma(time_s, velocity[0], position[0]),
        std::fma(time_s, velocity[1], position[1]),
        std::fma(time_s, velocity[2], position[2]),
    };
    return {time_s, norm(separation)};
}

} // namespace collision
