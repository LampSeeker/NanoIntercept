#include "pipeline.hpp"
#include <algorithm>
#include <cmath>
#include <ranges>

namespace guidance {

AutonomousGuidancePipeline::AutonomousGuidancePipeline(
    double fx, double fy, double cx, double cy, double target_real_width,
    const std::optional<Eigen::Matrix3d>& cam_to_body_rot,
    double conf_thres, int top_k, double iou_threshold, double lambda_ocm,
    int max_age, bool use_gmc, bool use_kalman_net,
    double nav_constant, double max_accel, double mass_kg,
    double attitude_kp, double safe_radius, double latency_sec
)
    : tracker(iou_threshold, lambda_ocm, max_age, 1, use_gmc),
      guidance(nav_constant, max_accel, mass_kg, attitude_kp),
      conf_thres_(conf_thres),
      top_k_(top_k),
      safe_radius_(safe_radius),
      latency_sec_(latency_sec),
      fx_(fx), fy_(fy), cx_(cx), cy_(cy),
      target_real_width_(target_real_width),
      cam_to_body_rot_(cam_to_body_rot) {
    if (use_kalman_net) {
        kalman_net.emplace();
    }
}

void AutonomousGuidancePipeline::reset() {
    tracker.reset();
    estimators.clear();
    locked_track_id.reset();
    if (kalman_net.has_value()) {
        kalman_net->reset_hidden();
    }
}

TargetInEKF& AutonomousGuidancePipeline::get_or_create_estimator(int track_id) {
    auto [it, _] = estimators.try_emplace(
        track_id,
        fx_, fy_, cx_, cy_, target_real_width_, cam_to_body_rot_
    );
    return it->second;
}

std::optional<TrackOutput> AutonomousGuidancePipeline::select_target_track(
    std::span<const TrackOutput> tracks,
    std::optional<int> preferred_track_id
) {
    if (tracks.empty()) {
        return std::nullopt;
    }

    if (const auto wanted_id = preferred_track_id.has_value() ? preferred_track_id : locked_track_id;
        wanted_id.has_value()) {
        const int target_id = *wanted_id;

        if (const auto it = std::ranges::find(tracks, target_id, &TrackOutput::track_id);
            it != tracks.end()) {
            return *it;
        }

        // 일시적 미탐지/폐색 중에도 트래커 내에 살아있다면 기존 락온 ID 유지 대기
        const bool still_alive = std::ranges::any_of(tracker.tracks, [target_id](const KalmanOCSORTTrack& trk) {
            return trk.id == target_id && trk.time_since_update <= 5;
        });
        if (still_alive) {
            return std::nullopt;
        }
    }

    const auto best_it = std::ranges::max_element(tracks, {}, &TrackOutput::score);
    locked_track_id = best_it->track_id;
    return *best_it;
}

PipelineOutput AutonomousGuidancePipeline::step_from_raw_yolo(
    const Eigen::MatrixXd& raw_yolo_output,
    const Eigen::Vector3d& self_pos,
    const Eigen::Vector3d& self_vel,
    const Eigen::Matrix3d& self_rot,
    const cv::Mat& frame_bgr,
    double dt,
    const std::optional<Eigen::Vector3d>& omega_self,
    double shutter_dt,
    std::optional<int> preferred_track_id,
    std::span<const ObstacleState> obstacle_states,
    const std::optional<Eigen::Vector3d>& target_accel_est
) {
    const auto detections = yolo26_postprocess(raw_yolo_output, conf_thres_, top_k_);
    return step_from_detections(
        detections, self_pos, self_vel, self_rot, frame_bgr, dt,
        omega_self, shutter_dt, preferred_track_id, obstacle_states, target_accel_est
    );
}

PipelineOutput AutonomousGuidancePipeline::step_from_detections(
    std::span<const Detection2D> detections,
    const Eigen::Vector3d& p_self,
    const Eigen::Vector3d& v_self,
    const Eigen::Matrix3d& r_self,
    const cv::Mat& frame_bgr,
    double dt,
    const std::optional<Eigen::Vector3d>& omega_self,
    double shutter_dt,
    std::optional<int> preferred_track_id,
    std::span<const ObstacleState> obstacle_states,
    const std::optional<Eigen::Vector3d>& target_accel_est
) {
    PipelineOutput out;
    std::vector<Detection2D> det_vec(detections.begin(), detections.end());
    out.tracks = tracker.update(det_vec, frame_bgr);

    Eigen::Vector3d los_vec = r_self.col(0);

    if (const auto selected = select_target_track(out.tracks, preferred_track_id); selected.has_value()) {
        const int tid = selected->track_id;
        locked_track_id = tid;
        TargetInEKF& est = get_or_create_estimator(tid);

        KalmanNetGainEstimator* knet_ptr = kalman_net.has_value() ? &(*kalman_net) : nullptr;
        auto [future_pos, vel] = est.update(
            Eigen::Vector2d(selected->cx, selected->cy),
            selected->w,
            p_self,
            r_self,
            dt,
            latency_sec_,
            omega_self,
            shutter_dt,
            target_accel_est,
            knet_ptr
        );
        out.target_future_pos = future_pos;
        out.target_vel = vel;

        auto [a_pursuit, omega_los, v_closing] = guidance.compute_pursuit_accel(
            p_self, v_self, future_pos, vel, target_accel_est
        );
        out.a_pursuit = a_pursuit;
        out.omega_los = omega_los;
        out.v_closing = v_closing;
        los_vec = future_pos - p_self;
    } else if (locked_track_id.has_value() && estimators.contains(*locked_track_id)) {
        out.target_occluded = true;
        TargetInEKF& est = estimators.at(*locked_track_id);
        if (est.initialized) {
            est.predict(dt);
            const Eigen::Vector3d vel = est.X.block<3, 1>(0, 3);
            const Eigen::Vector3d future_pos = est.X.block<3, 1>(0, 4) + vel * latency_sec_;
            out.target_vel = vel;
            out.target_future_pos = future_pos;

            auto [a_pursuit, omega_los, v_closing] = guidance.compute_pursuit_accel(
                p_self, v_self, future_pos, vel, target_accel_est
            );
            out.a_pursuit = a_pursuit;
            out.omega_los = omega_los;
            out.v_closing = v_closing;
            los_vec = future_pos - p_self;
        }
    }

    double avoid_buffer_scale = 1.0;
    for (const auto& [obs_pos, obs_vel] : obstacle_states) {
        out.a_avoid += guidance.compute_collision_avoidance_accel(
            p_self, v_self, obs_pos, obs_vel, safe_radius_
        );

        if (safe_radius_ > 1e-3) {
            const Eigen::Vector3d r_obs = obs_pos - p_self;
            const double dist_obs = std::max(r_obs.norm(), 1e-3);
            const Eigen::Vector3d v_rel_obs = obs_vel - v_self;
            const double vc_obs = -v_rel_obs.dot(r_obs / dist_obs);
            if (vc_obs > 0.1) {
                const Eigen::Vector3d zem_obs = r_obs + v_rel_obs * (dist_obs / vc_obs);
                const double zem_ratio = zem_obs.norm() / safe_radius_;
                if (zem_ratio < 1.35) {
                    avoid_buffer_scale = std::min(avoid_buffer_scale, std::max(0.0, (zem_ratio - 1.0) / 0.35));
                }
            }
        }
    }

    if (out.a_avoid.norm() > 1e-6) {
        out.a_cmd = guidance.clip_accel(out.a_avoid);
    } else {
        out.a_cmd = guidance.clip_accel(out.a_pursuit * avoid_buffer_scale);
    }

    auto [thrust_des, omega_des, r_des] = guidance.accel_to_attitude_rates(
        out.a_cmd, r_self, los_vec
    );
    out.thrust_des = thrust_des;
    out.omega_des = omega_des;
    out.R_des = r_des;
    out.target_track_id = locked_track_id;

    return out;
}

} // namespace guidance
