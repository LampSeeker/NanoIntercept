#include "pipeline.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

struct StepInput {
    Eigen::Vector3d self_pos;
    Eigen::Vector3d self_vel;
    Eigen::Vector3d obs_pos;
    Eigen::Vector3d obs_vel;
    std::vector<guidance::Detection2D> dets;
};

struct RefOutput {
    int track_id;
    int occluded;
    Eigen::Vector3d a_cmd;
    double thrust_des;
    Eigen::Vector3d omega_des;
};

int main() {
    std::ifstream fin("../../src/cpp/bench_input.txt");
    std::ifstream fref("../../src/cpp/bench_ref_py.txt");
    if (!fin.is_open() || !fref.is_open()) {
        std::cerr << "Error: Run 'python3 ../../src/cpp/benchmark_pipeline.py' first!\n";
        return 1;
    }

    int num_steps = 0;
    fin >> num_steps;

    std::vector<StepInput> inputs(num_steps);
    std::vector<RefOutput> refs(num_steps);

    for (int i = 0; i < num_steps; ++i) {
        int has_det = 0;
        guidance::Detection2D d;
        fin >> inputs[i].self_pos.x() >> inputs[i].self_pos.y() >> inputs[i].self_pos.z()
            >> inputs[i].self_vel.x() >> inputs[i].self_vel.y() >> inputs[i].self_vel.z()
            >> inputs[i].obs_pos.x() >> inputs[i].obs_pos.y() >> inputs[i].obs_pos.z()
            >> inputs[i].obs_vel.x() >> inputs[i].obs_vel.y() >> inputs[i].obs_vel.z()
            >> has_det >> d.cx >> d.cy >> d.w >> d.h >> d.score >> d.class_id;
        if (has_det) {
            inputs[i].dets.push_back(d);
        }

        fref >> refs[i].track_id >> refs[i].occluded
             >> refs[i].a_cmd.x() >> refs[i].a_cmd.y() >> refs[i].a_cmd.z()
             >> refs[i].thrust_des
             >> refs[i].omega_des.x() >> refs[i].omega_des.y() >> refs[i].omega_des.z();
    }

    guidance::AutonomousGuidancePipeline pipe(
        600.0, 600.0, 320.0, 240.0, 0.45, std::nullopt,
        0.35, 300, 0.2, 0.2, 30, false, false
    );
    const Eigen::Matrix3d eye = Eigen::Matrix3d::Identity();

    // Warmup
    for (int i = 0; i < std::min(20, num_steps); ++i) {
        std::vector<guidance::ObstacleState> obs{{inputs[i].obs_pos, inputs[i].obs_vel}};
        auto _ = pipe.step_from_detections(inputs[i].dets, inputs[i].self_pos, inputs[i].self_vel, eye, cv::Mat(), 0.02, std::nullopt, 0.0, std::nullopt, obs);
    }

    // 본 측정
    pipe.reset();
    std::vector<guidance::PipelineOutput> cpp_outs;
    cpp_outs.reserve(num_steps);

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < num_steps; ++i) {
        std::vector<guidance::ObstacleState> obs{{inputs[i].obs_pos, inputs[i].obs_vel}};
        cpp_outs.push_back(
            pipe.step_from_detections(inputs[i].dets, inputs[i].self_pos, inputs[i].self_vel, eye, cv::Mat(), 0.02, std::nullopt, 0.0, std::nullopt, obs)
        );
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    // Python vs C++ 최대 오차 계산
    double max_err_accel = 0.0;
    double max_err_thrust = 0.0;
    double max_err_omega = 0.0;
    int id_mismatches = 0;

    for (int i = 0; i < num_steps; ++i) {
        if (cpp_outs[i].target_track_id.value_or(-1) != refs[i].track_id) id_mismatches++;
        max_err_accel = std::max(max_err_accel, (cpp_outs[i].a_cmd - refs[i].a_cmd).lpNorm<Eigen::Infinity>());
        max_err_thrust = std::max(max_err_thrust, std::abs(cpp_outs[i].thrust_des - refs[i].thrust_des));
        max_err_omega = std::max(max_err_omega, (cpp_outs[i].omega_des - refs[i].omega_des).lpNorm<Eigen::Infinity>());
    }

    const double us_per_step = (elapsed_ms * 1000.0) / num_steps;
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "[C++20 Benchmark] " << num_steps << " steps | Total: " << elapsed_ms
              << " ms | Avg: " << std::setprecision(2) << us_per_step << " us/step ("
              << static_cast<int>(1e6 / us_per_step) << " Hz)\n\n";

    std::cout << std::scientific << std::setprecision(3);
    std::cout << "=== Numerical Parity (Python vs C++20) ===\n";
    std::cout << "Track ID Mismatches : " << id_mismatches << " / " << num_steps << "\n";
    std::cout << "Max Accel Error     : " << max_err_accel << " m/s^2\n";
    std::cout << "Max Thrust Error    : " << max_err_thrust << " N\n";
    std::cout << "Max Omega Error     : " << max_err_omega << " rad/s\n";

    return 0;
}
