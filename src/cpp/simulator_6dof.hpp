#pragma once

#include "module2_ocsort_gmc.hpp"
#include "module3_inekf_kalmannet.hpp"
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <deque>
#include <optional>
#include <random>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace guidance {

[[nodiscard]] inline Eigen::Matrix3d standard_cam_to_body() noexcept {
    Eigen::Matrix3d m;
    m << 0.0,  0.0, 1.0,
        -1.0,  0.0, 0.0,
         0.0, -1.0, 0.0;
    return m;
}

struct ObstaclePillar {
    double x = 0.0;
    double y = 0.0;
    double radius = 1.0;
    double z_min = 0.0;
    double z_max = 40.0;
    cv::Scalar color_bgr{70, 85, 165};

    [[nodiscard]] Eigen::Vector3d center_at_z(double z) const noexcept {
        return {x, y, std::clamp(z, z_min, z_max)};
    }
};

class Quadrotor6DoF {
public:
    double mass_kg = 1.2;
    double gravity = 9.81;
    double drag_coeff = 0.004;
    double tau_thrust = 0.02;
    double tau_omega = 0.03;
    double max_thrust = 45.0;
    double min_thrust = 0.5;
    double max_rate = 8.0;

    Eigen::Vector3d pos{0.0, 0.0, 15.0};
    Eigen::Vector3d vel{15.0, 0.0, 0.0};
    Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d omega_body = Eigen::Vector3d::Zero();
    double thrust_actual = 1.2 * 9.81;

    Quadrotor6DoF(
        Eigen::Vector3d init_pos = {0.0, 0.0, 15.0},
        Eigen::Vector3d init_vel = {15.0, 0.0, 0.0},
        Eigen::Matrix3d init_rot = Eigen::Matrix3d::Identity(),
        double mass = 1.2
    ) noexcept;

    [[nodiscard]] Eigen::Vector3d omega_world() const noexcept {
        return rot * omega_body;
    }

    void step(
        double thrust_des,
        const Eigen::Vector3d& omega_des_body,
        double dt,
        const std::optional<Eigen::Vector3d>& wind_accel = std::nullopt
    ) noexcept;
};

class SyntheticWorldRenderer {
public:
    SyntheticWorldRenderer(
        int width = 640,
        int height = 480,
        double fx = 600.0,
        double fy = 600.0,
        double cx = 320.0,
        double cy = 240.0,
        const std::optional<Eigen::Matrix3d>& cam_to_body_rot = std::nullopt,
        unsigned int seed = 123
    );

    [[nodiscard]] Eigen::Vector3d world_to_camera(
        const Eigen::Vector3d& point_world,
        const Eigen::Vector3d& self_pos,
        const Eigen::Matrix3d& self_rot
    ) const noexcept;

    // Returns {u, v, z_cam}
    [[nodiscard]] std::optional<Eigen::Vector3d> project_point(
        const Eigen::Vector3d& point_world,
        const Eigen::Vector3d& self_pos,
        const Eigen::Matrix3d& self_rot
    ) const noexcept;

    [[nodiscard]] static bool is_occluded_by_pillar(
        const Eigen::Vector3d& self_pos,
        const Eigen::Vector3d& target_pos,
        const ObstaclePillar& pillar
    ) noexcept;

    // Returns {frame_bgr, detections, occluded}
    [[nodiscard]] std::tuple<cv::Mat, std::vector<Detection2D>, bool> render_and_detect(
        const Eigen::Vector3d& self_pos,
        const Eigen::Matrix3d& self_rot,
        const Eigen::Vector3d& target_pos,
        double target_real_width = 0.45,
        std::span<const ObstaclePillar> obstacles = {},
        double pixel_noise_std = 0.6,
        std::mt19937* rng = nullptr
    ) const;

private:
    int width_, height_;
    double fx_, fy_, cx_, cy_;
    Eigen::Matrix3d R_c_b_;
    std::vector<Eigen::Vector3d> landmarks_;
    std::vector<cv::Scalar> landmark_colors_;
};

class SensorLatencyBuffer {
public:
    explicit SensorLatencyBuffer(int latency_steps = 2) noexcept;

    [[nodiscard]] std::pair<cv::Mat, std::vector<Detection2D>> push_and_pop(
        cv::Mat frame_bgr,
        std::vector<Detection2D> detections
    );

private:
    size_t latency_steps_;
    std::deque<std::pair<cv::Mat, std::vector<Detection2D>>> queue_;
};

} // namespace guidance
