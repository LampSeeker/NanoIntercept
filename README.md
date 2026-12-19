# TEST_Guidance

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

## 실행 및 테스트

```powershell
# 0) 인터랙티브 3D 웹 시뮬레이터 실행 (브라우저 자동 열기)
& ".\.venv\Scripts\python.exe" "TEST_Guidance\sim3d_server.py" --open-browser

# 1) 6-DoF 폐루프 3D 합성 카메라 시뮬레이터 실행 (output/*.mp4 생성)
& ".\.venv\Scripts\python.exe" "TEST_Guidance\run_6dof_visual_sim.py" --scenario all

# 2) 실제 YOLO26 ONNX + 영상 기반 통합 파이프라인 벤치마크
& ".\.venv\Scripts\python.exe" "TEST_Guidance\bench_video_tracking.py"

# 3) 경량 점질량 데모 실행
& ".\.venv\Scripts\python.exe" "TEST_Guidance\demo_simulation.py"

# 4) 단위 및 통합 테스트 실행
& ".\.venv\Scripts\python.exe" -m unittest discover -s "TEST_Guidance\tests" -v
```
