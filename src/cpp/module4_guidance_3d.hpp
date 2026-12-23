#pragma once

#include <Eigen/Dense>
#include <optional>
#include <string_view>
#include <tuple>
#include <utility>

namespace guidance {

[[nodiscard]] Eigen::Vector3d vee_map(const Eigen::Matrix3d& skew_mat) noexcept;

class GuidanceController3D {
public:
    explicit GuidanceController3D(
        double nav_constant = 4.0,
        double max_accel = 15.0,
        double mass_kg = 1.2,
        double attitude_kp = 6.0,
        double min_effective_range = 3.0,
        double min_vertical_accel = -6.0
    ) noexcept;

    [[nodiscard]] Eigen::Vector3d clip_accel(const Eigen::Vector3d& a_cmd) const noexcept;

    [[nodiscard]] std::tuple<Eigen::Vector3d, Eigen::Vector3d, double> compute_pursuit_accel(
        const Eigen::Vector3d& self_pos,
        const Eigen::Vector3d& self_vel,
        const Eigen::Vector3d& target_pos,
        const Eigen::Vector3d& target_vel,
        const std::optional<Eigen::Vector3d>& target_accel = std::nullopt,
        std::string_view mode = "vector_png"
    ) const;

    [[nodiscard]] static Eigen::Vector3d compute_range_free_los_rate(
        const Eigen::Vector3d& bearing_world,
        const Eigen::Vector3d& apparent_bearing_rate_world,
        const std::optional<Eigen::Vector3d>& omega_self_world = std::nullopt
    ) noexcept;

    [[nodiscard]] std::pair<Eigen::Vector3d, Eigen::Vector3d> compute_range_free_pursuit_accel(
        const Eigen::Vector3d& bearing_world,
        const Eigen::Vector3d& apparent_bearing_rate_world,
        const std::optional<Eigen::Vector3d>& omega_self_world,
        const Eigen::Vector3d& self_vel,
        double assumed_closing_speed = 30.0
    ) const noexcept;

    [[nodiscard]] Eigen::Vector3d compute_collision_avoidance_accel(
        const Eigen::Vector3d& self_pos,
        const Eigen::Vector3d& self_vel,
        const Eigen::Vector3d& obs_pos,
        const Eigen::Vector3d& obs_vel,
        double safe_radius = 3.0
    ) const noexcept;

    [[nodiscard]] std::tuple<double, Eigen::Vector3d, Eigen::Matrix3d> accel_to_attitude_rates(
        const Eigen::Vector3d& a_cmd,
        const Eigen::Matrix3d& self_rot_world,
        const Eigen::Vector3d& target_los_vec
    ) const noexcept;

private:
    double N_;
    double a_max_;
    double mass_;
    double k_R_;
    double min_effective_range_;
    double min_vertical_accel_;
    Eigen::Vector3d gravity_{0.0, 0.0, -9.81};
};

} // namespace guidance
