# Python·C++ 시뮬레이션

[프로젝트 개요로 돌아가기](../README.md)

모든 명령은 저장소 루트에서 PowerShell로 실행합니다. 3D 웹 화면은 현재 저장소와 같은 상위 디렉터리의 `spear-spatial-rag/node_modules/three`에서 Three.js를 읽습니다. 영상 벤치마크의 모델과 예제 영상은 별도로 준비합니다.

`TEST_Guidance/doc`의 심화 기술 명세서(모듈 1~4)를 기반으로 구현한 자율 인식·추적·상태추정·유도 파이프라인 패키지입니다.

## 구성

- `guidance_pipeline/module1_yolo26.py`
  - `yolo26_postprocess`: NMS 없는 Top-K 후처리 (`(1, 4+C, 8400)` 텐서 지원)
  - `yolo26_dual_output_postprocess` / `YOLO26ONNXDetector`: 듀얼 헤드 ONNX(`logits`, `pred_boxes`) 추론 지원
  - `newton_schulz_orthogonalize`, `compute_progloss`, `YOLO26TrainingLossNumpy` (STAL 소형 객체 강제 할당 + ProgLoss)
- `guidance_pipeline/module2_ocsort_gmc.py`
  - `MaskedGMCProcessor`: 탐지 객체 마스킹 + Shi-Tomasi + LK 광학흐름 + RANSAC 아핀 변환 추정
  - `KalmanOCSORTTrack`: 8차원 상태 벡터 `[u, v, a, h, vu, vv, va, vh]`, GMC 상태/공분산 동시 회전, OCM 방향성 비용, ORU 스냅샷 역산 복구
  - `hungarian_linear_sum_assignment` & `OCSORTTracker`
- `guidance_pipeline/module3_inekf_kalmannet.py`
  - `skew`, `exp_se23`, `log_se23`: 해석적 닫힌 형태(Closed-Form) $SE_2(3)$ 리 군 지수/로그 사상
  - `compensate_shutter_imu_rotation`: 셔터-IMU 타임스탬프 지연 보정
  - `TargetInEKF`: Bearing-Only + 깊이 보조 우불변 EKF 및 지연 보상 선행 예측
  - `KalmanNetGainEstimatorNumpy` (+ PyTorch `KalmanNetGainEstimator` 선택 지원)
- `guidance_pipeline/module4_guidance_3d.py`
  - `GuidanceController3D`: 3D Vector PNG / TPNG / APN, 비전 각속도 기반 무거리(Range-Free) 유도, ZEM/Time-to-Go 충돌 회피, 추력 벡터링 기반 목표 추력(`T_des`)·목표 각속도(`omega_des`) 변환
- `guidance_pipeline/pipeline.py`
  - `AutonomousGuidancePipeline`: 모듈 1~4 통합 폐루프 파이프라인
- `guidance_pipeline/simulator_6dof.py` & `run_6dof_visual_sim.py`
  - `Quadrotor6DoF`: 추력(`T_des`)·목표 각속도(`omega_des`) 추종 6-DoF 강체 동역학 + 항력·돌풍
  - `SyntheticWorldRenderer`: 텍스처 배경/가림 기둥/이동 타깃 3D OpenCV 카메라 렌더링 (`MaskedGMC`·`ORU`·`ZEM 회피` 동시 검증 및 MP4 HUD 녹화)
- `bench_video_tracking.py`
  - 실제 영상(`tools/models/bottles.mp4`) + `tools/models/yolo26n.onnx` 기반 모듈 1~4 실시간 파이프라인 벤치마크
- `sim3d_server.py` & `web/index.html`
  - Three.js 기반 **실시간 인터랙티브 3D 공간 시뮬레이터** (자유 시점/기체 추적, 3D 기체 자세·시선 벡터·InEKF 추정구·장애물 안전반경·온보드 OpenCV 카메라 POV 동시 표시)

## C++ 충돌 위험 계산 예제

`src/cpp/collision_risk.cpp`는 두 물체의 상대 위치와 상대 속도로부터 주어진 시간 안의 최근접 거리와 시각을 계산하는 오프라인 C++20 예제입니다. 상대 속도가 일정하다고 가정하며, 최근접 거리가 안전 반경과 같거나 작으면 `collision_risk=yes`를 출력합니다.

CMake 3.20 이상과 C++20 컴파일러, Eigen3, OpenCV가 필요합니다. Visual Studio Developer PowerShell에서 실행합니다. 아래 예제는 ONNX Runtime 연동을 끕니다.

```powershell
cmake -S src/cpp -B build/cpp -DUSE_ONNXRUNTIME=OFF
cmake --build build/cpp --config Release
& .\build\cpp\Release\collision_risk.exe 10 1 0 -2 0 0 2 10
```

인자는 `px py pz vx vy vz safe_radius_m horizon_s` 순서입니다. 위치와 속도는 같은 좌표계에서 각각 m, m/s 단위로 입력합니다. 예제의 최근접 시각은 5초이고 거리는 1m입니다.

### 계산 시간 비교

`TEST_Guidance` 폴더에서 다음을 실행합니다. Python 환경에 NumPy가 필요합니다.

```powershell
cmake -S src/cpp -B build/cpp -DUSE_ONNXRUNTIME=OFF
cmake --build build/cpp --config Release
& .\.venv\Scripts\python.exe .\src\python\benchmark_collision_risk.py .\build\cpp\Release\benchmark_collision_risk.exe
```

합성 입력 32,768건을 C++과 NumPy에 동일하게 전달하고 각 입력의 최근접 시각, 거리, 위험 판정을 비교합니다. 준비 실행 후 9회 측정한 건당 연산 시간의 중앙값과 범위를 출력합니다. NumPy는 입력을 한 건씩 처리하는 경우와 한 배열로 일괄 처리하는 경우를 모두 측정합니다. 입력 생성, 프로그램 시작, 입력·출력은 측정 구간에서 제외합니다.

## 실행 및 테스트

```powershell
# 0) 인터랙티브 3D 웹 시뮬레이터 실행 (브라우저 자동 열기)
& ".\.venv\Scripts\python.exe" ".\sim3d_server.py" --open-browser

# 1) 6-DoF 폐루프 3D 합성 카메라 시뮬레이터 실행 (output/*.mp4 생성)
& ".\.venv\Scripts\python.exe" ".\run_6dof_visual_sim.py" --scenario all

# 2) 실제 YOLO26 ONNX + 영상 기반 통합 파이프라인 벤치마크
& ".\.venv\Scripts\python.exe" ".\bench_video_tracking.py" --video .\tools\models\bottles.mp4 --model .\tools\models\yolo26n.onnx

# 3) 경량 점질량 데모 실행
& ".\.venv\Scripts\python.exe" ".\demo_simulation.py"

# 4) 단위 및 통합 테스트 실행
& ".\.venv\Scripts\python.exe" -m unittest discover -s ".\tests" -v
```
