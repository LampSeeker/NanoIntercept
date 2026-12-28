<div align="center">

# TEST_Guidance

**Vision-Based Autonomous Guidance Pipeline — Kalman / `SE₂(3)` InEKF · OC-SORT + GMC · 3D PNG / TPNG / APN**

모듈형 비전 탐지(**YOLO26**) → 다중 객체 추적(**Masked GMC + OC-SORT + ORU**) → 리 군 상태 추정(**`SE₂(3)` Right-Invariant InEKF / KalmanNet**) → 3차원 유도·회피(**Vector PNG / TPNG / APN + ZEM**) 파이프라인을 Python·C++20으로 구현하고, **힙 할당 0** 정적 코어로 축소해 **XIAO ESP32-S3 + Grove Vision AI V2 (`OV5647 160°`)**에 올린 저장소입니다.

[라이브 3D 샌드박스](https://lampseeker.github.io/demos/guidance/) · [검증 현황](#검증-현황) · [알고리즘 구성](#알고리즘-파이프라인-모듈-14) · [시뮬레이션 텔레메트리](#폐루프-시뮬레이션-결과) · [ESP32-S3 실측](#esp32-s3-실측-벤치마크-qemu) · [빌드·테스트](#빌드-및-테스트)

<br/>

<img src="docs/media/pipeline-architecture.svg" alt="Autonomous Vision-Guided Interception Pipeline: YOLO26, OC-SORT+GMC, SE2(3) Right-InEKF, 3D PNG/TPNG/ZEM" width="960" />

</div>

> **저장소 분리 안내:** Unreal Engine 5.8 서울 상공 아스널 버드·군집 HMARL 시뮬레이터는 **[LampSeeker/SkyCarrier](https://github.com/LampSeeker/SkyCarrier)** 로 커밋 이력을 보존해 분리되었습니다.

---

## 폐루프 시뮬레이션 결과

`run_6dof_visual_sim.py` (`dt = 20 ms`, `latency = 35 ms`, `N = 4.5`, `seed = 42`)에서 **실제 실행한** 6-DoF 폐루프 추적·회피 궤적, `OCCLUDED` 구간 `SE₂(3)` InEKF 추정 오차 및 `ID:1` 재포착, `ZEM` 장애물 회피 가속도 명령입니다.

<div align="center">
  <img src="docs/media/guidance-telemetry.svg" alt="Real 6-DoF closed-loop guidance and SE2(3) InEKF telemetry across occlusion recovery and ZEM obstacle avoidance scenarios" width="960" />
</div>

| 시나리오 | 스텝 | 최소 표적 거리 | 장애물 최소 여유 | 차폐 / 재포착 |
| :--- | ---: | ---: | ---: | :--- |
| **`pursuit_occlusion`** (`Masked GMC` + `ORU` + `InEKF` coasting) | 155 (`3.10 s`) | **`1.53 m`** | — | **20프레임 차폐 → `t = 1.14 s`에 `ID:1` 재포착** |
| **`obstacle_avoidance`** (`Vector PNG` + `ZEM`, `R_safe = 6.0 m`) | 165 (`3.30 s`) | **`1.59 m`** | **`2.83 m`** | 기둥(`r = 1.2 m`) 우회 후 표적 수렴 |

> Panel C에서 차폐 구간(`0.74–1.12 s`, 노란 음영) 동안 관측 없이 `InEKF`가 예측만으로 코스팅하며 오차가 `1.88 m`까지 상승했다가, `1.14 s` 재포착 이후(`t ≥ 1.5 s`) 평균 **`0.22 m`**(`0.11–0.26 m`)로 수렴합니다.  
> 브라우저에서 파라미터(`FOV`, `Latency`, `Guidance Law`, `Evasion G`)를 바꿔가며 실험하려면 [Three.js + `core.wasm` 샌드박스](https://lampseeker.github.io/demos/guidance/)를 열어보세요.

---

## 검증 현황

| 계층 | 내용 | 상태 | 근거 |
| :--- | :--- | :---: | :--- |
| **알고리즘 참조 (Python)** | 모듈 1~4 (`YOLO26`, `OC-SORT+GMC`, `SE₂(3) InEKF`, `PNG/TPNG/APN`) + `Quadrotor6DoF` | **Verified (Sim)** | 위 텔레메트리 실측 (`1.53 m` / `1.59 m`), `unittest` |
| **임베디드 코어 (C++20)** | `OCSORTCore` · `TargetInEKFCore` · `GuidanceController3DCore` (`-fno-exceptions -fno-rtti`) | **Verified (Host)** | PC/WSL g++ 단위 테스트, `float`/`double` 30프레임 오차 `2e-6 m/s²` |
| **UART 프로토콜** | `VisionTxBridge` ↔ `VisionUartParser` (`0xAA 0x55`, CRC16-CCITT) | **Verified (Host)** | 정상/분할/노이즈/CRC 오류 테스트 통과 |
| **XIAO ESP32-S3 펌웨어** | ESP-IDF v5.5.7 빌드 + UART1 루프백 + 전체 파이프라인 실행 | **Verified (QEMU)** | `elapsed_us=3,082 µs`, 스택 여유 `5,340 B`, WSL–QEMU 차이 `0.0` |
| **브라우저 샌드박스** | Three.js + `core.wasm`, `Pure Pursuit / PNG / APN`, `160°`/`60°` 이중 시커 콘 | **Sim (Live)** | `node --test` 7/7 통과, [라이브 데모](https://lampseeker.github.io/demos/guidance/) |
| **실물 보드 시험** | 240 MHz XIAO 실측 주기(Hz), Grove Vision AI V2 실물 UART 송수신 | **Pending HW** | 배선 가이드·송신 브리지 헤더 준비 완료 |

---

## 알고리즘 파이프라인 (모듈 1–4)

| 모듈 | 참조 구현 (Python) | 임베디드 코어 (C++20, Zero Heap) | 핵심 수식 · 기법 |
| :--- | :--- | :--- | :--- |
| **1. Detection** | `guidance_pipeline/module1_yolo26.py` | `firmware/grove_vision_ai_v2/vision_tx_bridge.hpp` | NMS-free Top-K / Dual-Head, `STAL` + `ProgLoss`, Top-16 필터링 + `CRC16-CCITT` |
| **2. Tracking & GMC** | `guidance_pipeline/module2_ocsort_gmc.py` | [src/cpp/core/ocsort_core.hpp](src/cpp/core/ocsort_core.hpp) | 상태 `[u, v, a, h, vu, vv, va, vh]`, `OCM` 방향성 비용, `ORU` 스냅샷 역산 복구, `MaskedGMC` (MCU에서는 외부 `affine_3x3` 선택 입력) |
| **3. State Estimation** | `guidance_pipeline/module3_inekf_kalmannet.py` | [src/cpp/core/inekf_core.hpp](src/cpp/core/inekf_core.hpp) | `SE₂(3)` 해석적 지수/로그 사상, 셔터-IMU 지연 회전 보정, Bearing-Only + 깊이 보조 우불변 `InEKF` (+ 호스트용 `KalmanNet` 선택 지원) |
| **4. 3D Guidance** | `guidance_pipeline/module4_guidance_3d.py` | [src/cpp/core/guidance_3d_core.hpp](src/cpp/core/guidance_3d_core.hpp) | `a_cmd = N · Vc · (Ω_los × u_r)` (`Vector PNG` / `TPNG` / `APN`), 무거리 LOS Rate, `ZEM` 장애물 회피, `T_des`·`ω_des` 변환 |
| **UART1 Protocol** | — | [src/cpp/core/vision_uart_parser.hpp](src/cpp/core/vision_uart_parser.hpp) | `#pragma pack(push, 1)`, `13 B` 하트비트 ~ `365 B` 풀 프레임, `0xAA 0xAA 0x55` 재동기화, 1바이트 상태 머신 파서 |

상세 수식과 유도 과정은 `doc/` 기술 명세서 4편에 정리되어 있습니다:
[simulation.md](doc/simulation.md) · `모듈1_YOLO26_및_모듈2_OCSORT_심화기술명세_v2.md` · `모듈3_3D공간변환_InEKF_KalmanNet_심화기술명세.md` · `모듈4_3D비례항법유도_PNG_APN_심화기술명세.md`

---

## 임베디드 포팅 설계 결정

1. **힙 할당 0 · 예외 0 (`-fno-exceptions -fno-rtti`)**: `std::vector`, `std::map`, `<stdexcept>`, `<random>`, OpenCV, ONNX Runtime을 모두 제거하고 `16 tracks × 16 detections × 8 obs ring` 정적 풀로 구성했습니다. 소형 고정 행렬(`3×3`, `8×8`, `9×9`)만 Eigen 고정 크기 타입을 유지해 안정성과 가독성을 챙겼습니다.
2. **GMC / KalmanNet 분리**: 카메라 영상은 비전 보드에만 있으므로 XIAO 코어에서는 GMC를 제외하고 선택적 `affine_3x3`(미입력 시 항등행렬)만 받도록 분리했습니다. 학습 가중치가 없는 `KalmanNet`도 MCU 빌드에서는 제외하고 순수 `TargetInEKFCore`만 올립니다.
3. **`float` 기본 + `double` 패리티 검증**: `-DGUIDANCE_REAL_DOUBLE` 플래그 하나로 동일한 소스를 `double`로 컴파일해 비교하며, 30프레임 기준 오차 `2e-6 m/s²`를 확인했습니다.
4. **이중 보드 바이너리 UART (`921600 bps`, 8N1)**: `std::memcpy` 기반 정렬 안전 언패킹과 CRC16-CCITT로 바이트 분할·노이즈 환경에서도 프레임을 복구합니다.

### 하드웨어 배선

| Grove Vision AI V2 | XIAO ESP32-S3 | 비고 |
| :--- | :--- | :--- |
| UART TX | **D1 (`GPIO_NUM_2`, RX)** | 기본 `VISION_UART_RX_PIN` |
| UART RX | **D0 (`GPIO_NUM_1`, TX)** | 기본 `VISION_UART_TX_PIN` |
| GND | **GND** | 공통 접지 |

SSCMA / Himax WE2 콜백 연동 예시: [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md)

---

## ESP32-S3 실측 벤치마크 (QEMU)

ESP-IDF v5.5.7 / Xtensa GCC 14.4.0 / `8 MB Flash` / `CONFIG_ESP_MAIN_TASK_STACK_SIZE=12288` 기준입니다. 기준선 기록은 [firmware/xiao_esp32s3/MEMORY.md](firmware/xiao_esp32s3/MEMORY.md)에 있습니다.

| 항목 | 기본 앱 (기준선) | 코어 + UART1 통합 후 | 비고 |
| :--- | ---: | ---: | :--- |
| 링크 맵 이미지 크기 | 162,409 B | **275,821 B** | 1 MB 앱 파티션 **~74% 여유** (`size.txt`) |
| 공유 D/IRAM 사용 | 54,307 B | **107,955 B** | **233,805 B 남음 (31.6% 사용)** |
| `.bss` | 2,160 B | **50,544 B** | 정적 풀 반영 (힙 할당 0) |
| 내부 8-bit 힙 여유 (QEMU) | 391,560 B | **328,532 B** | 최소 여유 `328,516 B` · 최대 블록 `262,144 B` |
| 메인 태스크 스택 최소 여유 | 2,444 B | **5,340 B** | 코어 실행 전 `11,148 B` → 후 `5,340 B` |
| 1프레임 루프백 시간 (`elapsed_us`) | — | **3,082 µs** | QEMU 단일 트랙 (`parsed=1, crc_err=0, len_err=0`) |
| 객체 크기 (`float`, 32-bit Xtensa) | — | `OCSORTCore` **46,232 B** · `InEKF` **816 B** · `Ctrl` **36 B** · `Parser` **384 B** | `qemu.log` 실측 |
| `float` vs `double` 오차 (30프레임) | — | **`2e-6 m/s²`** | WSL–QEMU 차이 `0.0` |

> 위 수치는 QEMU 가상 머신 기준이며, 실물 XIAO ESP32-S3(240 MHz) 주기(Hz)와 Grove Vision AI V2 실물 UART 통신 시험은 별도 검증 대상입니다.

---

## 저장소 구조

```text
TEST_Guidance/
├─ guidance_pipeline/            # Python 참조 구현 (모듈 1~4 및 6-DoF 시뮬레이터)
├─ src/cpp/core/                 # 힙·예외 없는 C++20 코어 및 UART 프로토콜/파서
├─ firmware/
│  ├─ xiao_esp32s3/              # ESP-IDF 펌웨어, UART1 루프백, MEMORY.md
│  └─ grove_vision_ai_v2/        # Himax WE2 / SSCMA 송신 브리지 헤더 및 배선 가이드
├─ web/sky-carrier/              # Three.js + core.wasm 실시간 3D 요격 샌드박스
├─ docs/media/                   # README 아키텍처·텔레메트리 SVG
├─ tests/                        # C++ 코어/UART, Python, Node 단위 테스트
├─ doc/                          # 모듈 1~4 심화 기술 명세서 & simulation.md
└─ runtime/                      # Docker 실행 환경 및 PX4/ROS 2 참고 문서
```

---

## 빌드 및 테스트

### 1. 임베디드 코어 & UART 단위 테스트 (WSL / Linux)

```bash
g++ -std=c++20 -O2 -Wall -Wextra -fno-exceptions -fno-rtti -ffp-contract=off \
  -I/usr/include/eigen3 -Isrc/cpp/core \
  tests/test_guidance_core.cpp src/cpp/core/guidance_3d_core.cpp \
  src/cpp/core/inekf_core.cpp src/cpp/core/ocsort_core.cpp \
  -o /tmp/test_guidance_core && /tmp/test_guidance_core

g++ -std=c++20 -O2 -Wall -Wextra -fno-exceptions -fno-rtti -ffp-contract=off \
  -I/usr/include/eigen3 -Isrc/cpp/core -Ifirmware/grove_vision_ai_v2 \
  tests/test_vision_tx_bridge.cpp src/cpp/core/vision_uart_parser.cpp \
  -o /tmp/test_vision_tx_bridge && /tmp/test_vision_tx_bridge

g++ -std=c++20 -O2 -Wall -Wextra -fno-exceptions -fno-rtti -ffp-contract=off \
  -I/usr/include/eigen3 -Isrc/cpp/core \
  tests/test_vision_uart_parser.cpp src/cpp/core/vision_uart_parser.cpp \
  -o /tmp/test_vision_uart_parser && /tmp/test_vision_uart_parser
```

### 2. XIAO ESP32-S3 펌웨어 빌드 & QEMU 스모크 테스트

```powershell
.\Build-XIAO.cmd
```

또는 WSL에서:

```bash
bash firmware/xiao_esp32s3/build.sh --test
```

### 3. Python 6-DoF 시뮬레이션 & 단위 테스트

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python
.\.venv\Scripts\python.exe run_6dof_visual_sim.py --scenario all
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
node --test tests/board_lab.test.cjs
```

### 4. 브라우저 3D 샌드박스 (Three.js + Vite)

```bash
cd web/sky-carrier
node --test tests/sim.test.js tests/vision.test.js
npm run dev              # http://127.0.0.1:5173/replay.html (요격 샌드박스)
npm run build:portfolio  # GitHub Pages 정적 번들 (dist-portfolio/)
```

---

## 관련 저장소 & 문서

- **분리된 저장소**: [LampSeeker/SkyCarrier](https://github.com/LampSeeker/SkyCarrier) (UE 5.8 서울 상공 아스널 버드·군집 HMARL)
- **문서**: [doc/simulation.md](doc/simulation.md) · [web/sky-carrier/README.md](web/sky-carrier/README.md) · [firmware/xiao_esp32s3/README.md](firmware/xiao_esp32s3/README.md) · [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md) · [runtime/README.md](runtime/README.md) · [README_PX4_SIM.md](README_PX4_SIM.md)
- **브랜치**: 개발 기준 브랜치는 `develop`입니다. 기능 작업은 `develop`에서 `feature/*`를 만들어 진행하고 PR로 통합합니다.
