# PX4 SITL + Gazebo + ROS2 연동 패키지

`TEST_Guidance` 폴더 루트에 압축을 그대로 푸신 뒤 사용하세요.

## 포함 파일
1. `docker/Dockerfile.px4`: Ubuntu 22.04 + ROS2 Humble + PX4-Autopilot + Gazebo + Micro-XRCE-DDS-Agent 빌드 환경
2. `compose.px4.yaml`: WSLg GUI 화면 출력 및 현재 폴더(`/workspace/project`) 실시간 마운트 설정
3. `px4_ros2_bridge.py`: Gazebo 카메라 토픽(`/camera`) 수신 및 `guidance_pipeline` 유도 명령 송신 노드
4. `Start-PX4-Sim.cmd`: 원클릭 빌드 및 컨테이너 접속 스크립트

## 실행 순서
1. `Start-PX4-Sim.cmd` 더블클릭 (첫 빌드 시 약 10~15분 소요)
2. 컨테이너 접속 후 터미널 3개를 열어 각각 아래 명령 실행:
   - 터미널 1: `cd /root/PX4-Autopilot && make px4_sitl gz_x500_mono_cam`
   - 터미널 2: `MicroXRCEAgent udp4 -p 8888`
   - 터미널 3: `source /opt/ros/humble/setup.bash && ros2 run ros_gz_bridge parameter_bridge /camera@sensor_msgs/msg/Image[gz.msgs.Image`
3. 새 터미널에서 브릿지 노드 실행:
   - `source /opt/ros/humble/setup.bash && cd /workspace/project && python3 px4_ros2_bridge.py`
