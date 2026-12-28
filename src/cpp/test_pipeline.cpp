#include "pipeline.hpp"
#include <iostream>

int main() {
    guidance::AutonomousGuidancePipeline pipe;

    // 1. 가상의 YOLO26 원시 출력 (5채널: cx, cy, w, h, score / 후보 1개)
    Eigen::MatrixXd raw_yolo(5, 1);
    raw_yolo << 335.0, 225.0, 45.0, 30.0, 0.92;

    // 2. 드론 현재 상태 (위치, 속도, 자세 회전행렬)
    Eigen::Vector3d self_pos(0.0, 0.0, 15.0);
    Eigen::Vector3d self_vel(12.0, 0.0, 0.0);
    Eigen::Matrix3d self_rot = Eigen::Matrix3d::Identity();

    // 3. 2프레임 연속 실행하여 추적 및 유도 명령 계산 검증
    auto out1 = pipe.step_from_raw_yolo(raw_yolo, self_pos, self_vel, self_rot);
    
    raw_yolo << 340.0, 222.0, 48.0, 32.0, 0.95;
    self_pos += self_vel * 0.02;
    auto out2 = pipe.step_from_raw_yolo(raw_yolo, self_pos, self_vel, self_rot);

    std::cout << "[C++ Pipeline Verification]\n";
    std::cout << "Locked Track ID : " << out2.target_track_id.value_or(-1) << "\n";
    std::cout << "Closing Velocity: " << out2.v_closing << " m/s\n";
    std::cout << "Accel Command   : " << out2.a_cmd.transpose() << " m/s^2\n";
    std::cout << "Desired Thrust  : " << out2.thrust_des << " N\n";
    std::cout << "Desired Omega   : " << out2.omega_des.transpose() << " rad/s\n";

    return 0;
}
