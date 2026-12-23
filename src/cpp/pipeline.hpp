#pragma once

#include "module1_yolo26.hpp"
#include "module2_ocsort_gmc.hpp"
#include "module3_inekf_kalmannet.hpp"
#include "module4_guidance_3d.hpp"
#include <map>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace guidance {

struct PipelineOutput {
    std::vector<TrackOutput> tracks;
    std::optional<int> target_track_id;
    bool target_occluded = false;
    std::optional<Eigen::Vector3d> target_future_pos;
    std::optional<Eigen::Vector3d> target_vel;
    Eigen::Vector3d a_pursuit = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_avoid = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_cmd = Eigen::Vector3d::Zero();
    double thrust_des = 0.0;
    Eigen::Vector3d omega_des = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R_des = Eigen::Matrix3d::Identity();
    Eigen::Vector3d omega_los = Eigen::Vector3d::Zero();
    double v_closing = 0.0;
};

using ObstacleState = std::pair<Eigen::Vector3d, Eigen::Vector3d>;

class AutonomousGuidancePipeline {
public:
    AutonomousGuidancePipeline(
        double fx = 600.0,
        double fy = 600.0,
        double cx = 320.0,
        double cy = 240.0,
        double target_real_width = 0.45,
        const std::optional<Eigen::Matrix3d>& cam_to_body_rot = std::nullopt,
        double conf_thres = 0.35,
        int top_k = 300,
        double iou_threshold = 0.2,
        double lambda_ocm = 0.2,
        int max_age = 30,
        bool use_gmc = true,
        bool use_kalman_net = false,
        double nav_constant = 4.0,
        double max_accel = 15.0,
        double mass_kg = 1.2,
        double attitude_kp = 6.0,
        double safe_radius = 3.0,
        double latency_sec = 0.035
    );

    void reset();

    [[nodiscard]] PipelineOutput step_from_raw_yolo(
        const Eigen::MatrixXd& raw_yolo_output,
        const Eigen::Vector3d& self_pos,
        const Eigen::Vector3d& self_vel,
        const Eigen::Matrix3d& self_rot,
        const cv::Mat& frame_bgr = cv::Mat(),
        double dt = 0.02,
        const std::optional<Eigen::Vector3d>& omega_self = std::nullopt,
        double shutter_dt = 0.0,
        std::optional<int> preferred_track_id = std::nullopt,
        std::span<const ObstacleState> obstacle_states = {},
        const std::optional<Eigen::Vector3d>& target_accel_est = std::nullopt
    );

    [[nodiscard]] PipelineOutput step_from_detections(
        std::span<const Detection2D> detections,
        const Eigen::Vector3d& self_pos,
        const Eigen::Vector3d& self_vel,
        const Eigen::Matrix3d& self_rot,
        const cv::Mat& frame_bgr = cv::Mat(),
        double dt = 0.02,
        const std::optional<Eigen::Vector3d>& omega_self = std::nullopt,
        double shutter_dt = 0.0,
        std::optional<int> preferred_track_id = std::nullopt,
        std::span<const ObstacleState> obstacle_states = {},
        const std::optional<Eigen::Vector3d>& target_accel_est = std::nullopt
    );

    OCSORTTracker tracker;
    std::map<int, TargetInEKF> estimators;
    std::optional<KalmanNetGainEstimator> kalman_net;
    GuidanceController3D guidance;
    std::optional<int> locked_track_id;

private:
    TargetInEKF& get_or_create_estimator(int track_id);
    [[nodiscard]] std::optional<TrackOutput> select_target_track(
        std::span<const TrackOutput> tracks,
        std::optional<int> preferred_track_id
    );

    double conf_thres_;
    int top_k_;
    double safe_radius_;
    double latency_sec_;
    double fx_, fy_, cx_, cy_, target_real_width_;
    std::optional<Eigen::Matrix3d> cam_to_body_rot_;
};

} // namespace guidance
