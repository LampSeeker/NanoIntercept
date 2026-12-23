#include "closest_approach.hpp"

#include <charconv>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string_view>

namespace {

bool parse_number(std::string_view text, double& value) {
    const auto end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, value);
    return result.ec == std::errc{} && result.ptr == end && std::isfinite(value);
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc != 9) {
        std::cerr << "Usage: collision_risk px py pz vx vy vz safe_radius_m horizon_s\n";
        return 2;
    }

    std::array<double, 8> values{};
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (!parse_number(argv[index + 1], values[index])) {
            std::cerr << "All arguments must be finite numbers.\n";
            return 2;
        }
    }

    const collision::Vec3 position{values[0], values[1], values[2]};
    const collision::Vec3 velocity{values[3], values[4], values[5]};
    const double safe_radius_m = values[6];
    const double horizon_s = values[7];
    if (safe_radius_m <= 0.0 || horizon_s < 0.0) {
        std::cerr << "Safe radius must be positive and horizon must be non-negative.\n";
        return 2;
    }
    if (!std::isfinite(collision::norm(position)) || !std::isfinite(collision::norm(velocity))) {
        std::cerr << "Position or velocity magnitude is out of range.\n";
        return 2;
    }

    const auto [time_s, distance_m] = collision::closest_approach(position, velocity, horizon_s);
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
              << "closest_time_s=" << time_s << '\n'
              << "closest_distance_m=" << distance_m << '\n'
              << "collision_risk=" << (distance_m <= safe_radius_m ? "yes" : "no") << '\n';
}
