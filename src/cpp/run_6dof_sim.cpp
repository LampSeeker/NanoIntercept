#include "pipeline.hpp"
#include "simulator_6dof.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

int main() {
    using namespace guidance;

    const double dt = 0.02; // 50 Hz 제어 루프
    const int max_steps = 300;
    const double intercept_radius = 1.0;

    Quadrotor6DoF quad({0.0, 0.0, 15.0}, {14.0, 0.0, 0.0}, Eigen::Matrix3d::Identity(), 1.2);
    SyntheticWorldRenderer renderer(640, 480, 600.0, 600.0, 320.0, 240.0, standard_cam_to_body(), 123);
    SensorLatencyBuffer latency_buf(2); // 40ms 센서 지연 모사

    AutonomousGuidancePipeline pipe(
        600.0, 600.0, 320.0, 240.0, 0.45, standard_cam_to_body(),
        0.35, 300, 0.2, 0.2, 30, true, false,
        4.0, 15.0, 1.2, 6.0, 3.0, 0.04
    );

    // 경로상 장애물 기둥 (폐색 및 ZEM 회피 동시 검증)
    std::vector<ObstaclePillar> pillars{
        {28.0, 0.6, 1.3, 0.0, 35.0}
    };

    // 회피기동 표적 초기 상태
    Eigen::Vector3d tgt_pos(58.0, 4.0, 17.5);
    Eigen::Vector3d tgt_vel(3.0, -1.8, 0.4);

    cv::VideoWriter writer(
        "../../output/sim_6dof_cpp.mp4",
        cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
        50.0,
        cv::Size(640, 480)
    );

    std::mt19937 rng(42);
    double min_dist = 1e9;
    int intercept_step = -1;
    int occluded_frames = 0;

    const auto t_start = std::chrono::steady_clock::now();

    for (int step = 0; step < max_steps; ++step) {
        const double t = step * dt;
        // 표적 횡방향 정현파 회피 기동
        tgt_vel.y() = -2.2 * std::cos(1.1 * t);
        tgt_pos += tgt_vel * dt;

        auto [raw_frame, raw_dets, true_occ] = renderer.render_and_detect(
            quad.pos, quad.rot, tgt_pos, 0.45, pillars, 0.6, &rng
        );
        if (true_occ) occluded_frames++;

        auto [delayed_frame, delayed_dets] = latency_buf.push_and_pop(raw_frame, std::move(raw_dets));

        std::vector<ObstacleState> obs_states;
        for (const auto& p : pillars) {
            obs_states.emplace_back(p.center_at_z(quad.pos.z()), Eigen::Vector3d::Zero());
        }

        const auto out = pipe.step_from_detections(
            delayed_dets, quad.pos, quad.vel, quad.rot, delayed_frame,
            dt, quad.omega_world(), 0.04, std::nullopt, obs_states
        );

        quad.step(out.thrust_des, out.omega_des, dt);

        // HUD 오버레이 렌더링
        if (writer.isOpened()) {
            cv::Mat hud = delayed_frame.clone();
            for (const auto& trk : out.tracks) {
                cv::Rect box(
                    static_cast<int>(trk.cx - trk.w * 0.5),
                    static_cast<int>(trk.cy - trk.h * 0.5),
                    static_cast<int>(trk.w),
                    static_cast<int>(trk.h)
                );
                cv::rectangle(hud, box, cv::Scalar(0, 255, 0), 2);
                cv::putText(hud, "ID:" + std::to_string(trk.track_id), {box.x, std::max(15, box.y - 5)},
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
            }
            const double dist = (tgt_pos - quad.pos).norm();
            const std::string status = out.target_occluded ? "OCCLUDED (InEKF Coasting)" : "LOCKED";
            cv::putText(hud, "Dist: " + std::to_string(dist).substr(0, 5) + "m | " + status,
                        {15, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(255, 255, 255), 2);
            writer.write(hud);
        }

        const double dist = (tgt_pos - quad.pos).norm();
        min_dist = std::min(min_dist, dist);
        if (dist <= intercept_radius) {
            intercept_step = step;
            break;
        }
    }

    const auto t_end = std::chrono::steady_clock::now();
    const double wall_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

    if (writer.isOpened()) writer.release();

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "=== C++20 6-DoF Closed-Loop Simulation Result ===\n";
    std::cout << "Outcome          : " << (intercept_step >= 0 ? "INTERCEPT SUCCESS!" : "MAX STEPS REACHED") << "\n";
    std::cout << "Intercept Time   : " << (intercept_step >= 0 ? intercept_step * dt : max_steps * dt) << " s (step " << intercept_step << ")\n";
    std::cout << "Min Miss Distance: " << min_dist << " m\n";
    std::cout << "Occluded Frames  : " << occluded_frames << " frames\n";
    std::cout << "Total Wall Time  : " << wall_ms << " ms (Rendering + Guidance)\n";
    std::cout << "Saved Video      : output/sim_6dof_cpp.mp4\n";

    return 0;
}
