<div align="center">

# TEST_Guidance

**유도·추정·추적 알고리즘을 공부하며 Python → C++20 → ESP32-S3(Zero Heap)까지 단계별로 내려가며 구현·검증한 저장소**

</div>

* **December 29, 2026** - Completed **AeroKit SDK Phases 1–5**:
  * **Phase 1**: Extracted standalone public headers (`include/aerokit/`), CMake profiles (`DESKTOP`/`EMBEDDED`/`WASM`), zero-heap Eigen workspace (`0` dynamic allocation symbols across `float32`, `float64`, `WASM`), and bit-exact parity (`SHA-256 2c2e95d0...`).
  * **Phase 2**: Added opt-in `nanobind` + `scikit-build-core` Python bindings (`-DAEROKIT_BUILD_PYTHON=ON`, `import aerokit`), verified with `EIGEN_RUNTIME_NO_MALLOC` and 481-frame bench parity (`max_est_err = 8.69e-6`).
  * **Phase 3**: Removed `include/aerokit/detail/` completely and encapsulated `OCSORTCore`/`TargetInEKFCore` behind Zero-Heap Static Pimpl (`alignas(16) std::byte storage_[]`, `std::launder`, `static_assert`).
  * **Phase 4**: Integrated `--backend python | cpp` into `run_6dof_visual_sim.py` (`8.61×` speedup on pure GNC core: `292.6 µs → 34.0 µs/step`).
  * **Phase 5**: Added `cmake --install` package export (`AeroKitConfig.cmake`, `AeroKit::*` targets) and [docs/INTEGRATION.md](docs/INTEGRATION.md) covering C++20, Unreal Engine 5, Python, and ESP-IDF.

> **프로젝트 한눈에 보기**
> 1. **Python (`guidance_pipeline/`)** — 탐지(`YOLO26`), 추적(`OC-SORT + GMC`), 상태 추정(`SE₂(3) InEKF / KalmanNet`), 3D 유도(`Vector PNG / TPNG / APN + ZEM`) 수식을 직접 구현하고 6-DoF 합성 카메라 환경에서 검증
> 2. **C++20 (`src/cpp/`)** — 동일 파이프라인을 PC용 C++20(OpenCV·Eigen)으로 이식해 Python 결과와 비교 검증 (`run_6dof_sim.cpp`, `benchmark_pipeline.cpp`)
> 3. **임베디드 MCU (`src/cpp/core/` + `firmware/`)** — OpenCV·ONNX·예외·힙 할당을 모두 제거하고 정적 풀 기반으로 축소해 `XIAO ESP32-S3` + `Grove Vision AI V2 (OV5647 160°)` 2보드 UART 구조로 통합 (**QEMU 검증 완료 · 실물 시험 대기**)

<div align="center">

[▶ 인터랙티브 3D 샌드박스 직접 열기](https://lampseeker-github-io.pages.dev/demos/guidance/) · [폐루프 시뮬레이션 결과](#폐루프-시뮬레이션-결과) · [3단계 구현 비교](#3단계-구현-비교) · [검증 현황](#검증-현황) · [ESP32-S3 실측](#esp32-s3-실측-벤치마크-qemu) · [빌드·테스트](#빌드-및-테스트)

<br/>

<a href="https://lampseeker-github-io.pages.dev/demos/guidance/">
  <img src="docs/media/live-sandbox.jpg" alt="Interactive 3D Drone Interception Sandbox — click to launch live demo" width="960" />
</a>

<sub><b>▲ 클릭하면 브라우저에서 직접 조작할 수 있는 실시간 3D 요격 샌드박스(<a href="https://lampseeker-github-io.pages.dev/demos/guidance/">lampseeker-github-io.pages.dev/demos/guidance/</a>)가 열립니다.</b><br/>GitHub README는 보안상 JavaScript·iframe 실행을 차단하므로, 인터랙티브 제어(<code>Pure Pursuit / PNG / APN</code>, <code>FOV 60°–160°</code>, <code>Latency 0–120 ms</code>, <code>Evasion G</code>)는 위 링크의 <code>Three.js + core.wasm</code> 정적 웹앱에서 제공합니다.</sub>

<br/><br/>

<img src="docs/media/pipeline-architecture.svg" alt="Autonomous Vision-Guided Interception Pipeline: YOLO26, OC-SORT+GMC, SE2(3) Right-InEKF, 3D PNG/TPNG/ZEM" width="960" />

</div>

---

## 3단계 구현 비교

| 단계 | 디렉터리 | 목적 | 의존성 / 제약 | 검증 상태 |
| :--- | :--- | :--- | :--- | :---: |
| **1. Python (알고리즘 구현)** | `guidance_pipeline/` | 수식·필터·유도 법칙 이해 및 6-DoF 폐루프 검증 | NumPy, OpenCV | **Verified (Sim)** |
| **2. C++20 (성능·구조 이식)** | `src/cpp/` | 동일 모듈 1–4를 C++20으로 포팅해 Python 대비 동작 확인 | Eigen3, OpenCV, ONNX (선택) | **Verified (Host)** |
| **3. MCU 코어 (하드웨어 적합화)** | `src/cpp/core/` + `firmware/` | 실제 프로세서(XIAO ESP32-S3 + Grove Vision AI V2) 제약 반영 | **힙 `0 B` · 예외 `0` · OpenCV 제외**, `float` 기본 | **Verified (QEMU)** / 실물 대기 |

### 모듈별 매핑 (Python → C++20 → MCU Core)

| 모듈 | Stage 1 · Python | Stage 2 · C++20 | Stage 3 · MCU Core (Zero Heap) | 핵심 수식 · 조정 내용 |
| :--- | :--- | :--- | :--- | :--- |
| **1. Detection** | `module1_yolo26.py` | `module1_yolo26.hpp` | `firmware/grove_vision_ai_v2/vision_tx_bridge.hpp` | NMS-free Top-K / Dual-Head, `STAL`+`ProgLoss` → 비전 보드 Top-16 필터링 + `CRC16-CCITT` 송신 |
| **2. Tracking & GMC** | `module2_ocsort_gmc.py` | `module2_ocsort_gmc.hpp` | [src/cpp/core/ocsort_core.hpp](src/cpp/core/ocsort_core.hpp) | `[u,v,a,h,vu,vv,va,vh]`, `OCM`·`ORU` → `16×16×8` 정적 풀, GMC는 외부 `affine_3x3` 선택 입력으로 분리 |
| **3. State Estimation** | `module3_inekf_kalmannet.py` | `module3_inekf_kalmannet.hpp` | [src/cpp/core/inekf_core.hpp](src/cpp/core/inekf_core.hpp) | `SE₂(3)` 우불변 `InEKF` + 셔터-IMU 지연 보정 → 가중치 없는 `KalmanNet` 제외, 순수 `InEKF` (`816 B`) |
| **4. 3D Guidance** | `module4_guidance_3d.py` | `module4_guidance_3d.hpp` | [src/cpp/core/guidance_3d_core.hpp](src/cpp/core/guidance_3d_core.hpp) | `a_cmd = N·Vc·(Ω_los × u_r)` (`PNG`/`TPNG`/`APN`), `ZEM` 회피 → 예외 제거, 에러 코드 반환 (`36 B`) |
| **UART1 Protocol** | — | — | [src/cpp/core/vision_uart_parser.hpp](src/cpp/core/vision_uart_parser.hpp) | `#pragma pack(push, 1)`, `13–365 B`, `0xAA 0x55`, 1바이트 상태 머신 파서 (`384 B`) |

수식 유도 과정은 `doc/` 기술 명세서 4편에 정리되어 있습니다:
[simulation.md](doc/simulation.md) · `모듈1_YOLO26_및_모듈2_OCSORT_심화기술명세_v2.md` · `모듈3_3D공간변환_InEKF_KalmanNet_심화기술명세.md` · `모듈4_3D비례항법유도_PNG_APN_심화기술명세.md`

---

## 폐루프 시뮬레이션 결과

Stage 1 파이프라인(`run_6dof_visual_sim.py`, `dt = 20 ms`, `latency = 35 ms`, `N = 4.5`, `seed = 42`)을 **실제 실행해 추출한** 6-DoF 추적·차폐·장애물 회피 텔레메트리입니다.

<div align="center">
  <img src="docs/media/guidance-telemetry.svg" alt="Real 6-DoF closed-loop guidance and SE2(3) InEKF telemetry across occlusion recovery and ZEM obstacle avoidance scenarios" width="960" />
</div>

| 시나리오 | 스텝 | 최소 표적 거리 | 장애물 최소 여유 | 차폐 / 재포착 |
| :--- | ---: | ---: | ---: | :--- |
| **`pursuit_occlusion`** (`Masked GMC` + `ORU` + `InEKF` coasting) | 155 (`3.10 s`) | **`1.53 m`** | — | **20프레임 차폐 → `t = 1.14 s`에 `ID:1` 재포착** |
| **`obstacle_avoidance`** (`Vector PNG` + `ZEM`, `R_safe = 6.0 m`) | 165 (`3.30 s`) | **`1.59 m`** | **`2.83 m`** | 기둥(`r = 1.2 m`) 우회 후 표적 수렴 |

> Panel C에서 차폐 구간(`0.74–1.12 s`, 노란 음영) 동안 관측 없이 `InEKF`가 예측만으로 코스팅하며 오차가 `1.88 m`까지 상승했다가, `1.14 s` 재포착 이후(`t ≥ 1.5 s`) 평균 **`0.22 m`**(`0.11–0.26 m`)로 수렴합니다.

### 브라우저 샌드박스 유도 법칙 비교 (`sim.js` 실측)

3계층 비주기 회피 표적(`Centripetal Catmull-Rom Spline` + 3-옥타브 `Perlin FBM` + `Singer / Random Telegraph`, 발진 원점 `(0, 12, 0)` 수렴)을 대상으로 **`30 Hz / 33 ms` 지연 비전 + `τ = 55 ms` 1차 오토파일럿 지연 + `14 G` 제한** 조건(`seed = 101..115`, 명중 반경 `2.00 m`)에서 실측한 결과입니다.

| 유도 법칙 | 명중률 | 평균 최근접 거리 | 최대 하중 |
| :--- | :---: | :---: | :---: |
| **`PP` (순수추격)** | `3 / 15` | `3.33 m` | `13.8 G` |
| **`PNG` (비례항법)** | `14 / 15` | `1.95 m` | `14.7 G` |
| **`APN` (보강 비례항법)** | **`14 / 15`** | **`1.87 m`** | `14.6 G` |

> 유일한 빗나감(`seed = 115`)은 `rng = 5.1 m` 초근접 구간에서 표적이 `160°` 화각을 벗어난 `OUT_OF_FOV`로, 최근접 거리는 **`2.10 m`**(명중 반경에서 `10 cm` 차이)였습니다.  
> 브라우저에서 직접 `순수추격 / PNG / APN`, `FOV`, `Latency`, `Evasion G`를 바꿔 실험하려면 [Three.js + `core.wasm` 샌드박스](https://lampseeker-github-io.pages.dev/demos/guidance/)를 열어보세요.

---

## Stage 3: 프로세서 제약에 맞춘 핵심 조정

1. **힙 할당 0 · 예외 0 (`-fno-exceptions -fno-rtti`)**: `std::vector`, `std::map`, `<stdexcept>`, `<random>`, OpenCV, ONNX Runtime을 모두 제거하고 `16 tracks × 16 detections × 8 obs ring` 정적 풀로 재설계했습니다. 소형 고정 행렬(`3×3`, `8×8`, `9×9`)만 Eigen 고정 크기 타입으로 유지했습니다.
2. **GMC / KalmanNet 분리**: 카메라 영상은 비전 보드에만 있으므로 XIAO 코어에서는 GMC를 제외하고 선택적 `affine_3x3`(미입력 시 항등행렬)만 받도록 분리했습니다. 학습 가중치가 없는 `KalmanNet`도 제외하고 순수 `TargetInEKFCore`만 올립니다.
3. **`float` 기본 + `double` 패리티 검증**: `-DGUIDANCE_REAL_DOUBLE` 플래그 하나로 동일 소스를 `double`로 컴파일해 비교하며, 30프레임 기준 오차 `2e-6 m/s²`를 확인했습니다.
4. **이중 보드 바이너리 UART (`921600 bps`, 8N1)**: `std::memcpy` 정렬 안전 언패킹과 `0xAA 0xAA 0x55` 재동기화, CRC16-CCITT 체크섬으로 바이트 분할·노이즈 환경에서도 프레임을 복구합니다.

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

## 검증 현황

| 계층 | 내용 | 상태 | 근거 |
| :--- | :--- | :---: | :--- |
| **Stage 1 · Python** | 모듈 1~4 + `Quadrotor6DoF` 6-DoF 시뮬레이션 | **Verified (Sim)** | 위 텔레메트리 실측 (`1.53 m` / `1.59 m`), `unittest` |
| **Stage 2 · C++20** | PC/WSL C++20 포팅 및 Python 대조 (`benchmark_pipeline.cpp`) | **Verified (Host)** | `src/cpp/` 빌드·테스트 |
| **Stage 3 · MCU 코어** | `OCSORTCore` · `TargetInEKFCore` · `GuidanceController3DCore` | **Verified (Host)** | `-fno-exceptions -fno-rtti`, `float`/`double` 오차 `2e-6 m/s²` |
| **UART 프로토콜** | `VisionTxBridge` ↔ `VisionUartParser` (`0xAA 0x55`, CRC16-CCITT) | **Verified (Host)** | 정상/분할/노이즈/CRC 오류 테스트 통과 |
| **XIAO ESP32-S3 펌웨어** | ESP-IDF v5.5.7 빌드 + UART1 루프백 + 파이프라인 실행 | **Verified (QEMU)** | `elapsed_us=3,082 µs`, 스택 여유 `5,340 B`, WSL–QEMU 차이 `0.0` |
| **브라우저 샌드박스** | Three.js + `core.wasm`, `Pure Pursuit / PNG / APN` | **Sim (Live)** | `node --test` 7/7 통과, [라이브 데모](https://lampseeker-github-io.pages.dev/demos/guidance/) |
| **실물 보드 시험** | 240 MHz XIAO 실측 주기(Hz), Grove Vision AI V2 실물 UART 송수신 | **Pending HW** | 배선 가이드·송신 브리지 헤더 준비 완료 |

---

## 저장소 구조

```text
TEST_Guidance/
├─ guidance_pipeline/            # Stage 1: Python 참조 구현 (모듈 1~4 + 6-DoF)
├─ src/cpp/                      # Stage 2: PC용 C++20 이식 및 벤치마크
│  └─ core/                      # Stage 3: 힙·예외 없는 MCU 코어 및 UART 프로토콜/파서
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

### Stage 1: Python 6-DoF 시뮬레이션 & 테스트

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python
.\.venv\Scripts\python.exe run_6dof_visual_sim.py --scenario all
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

### AeroKit C++20 SDK Install & Python Bindings

```bash
# C++20 SDK install (for external CMake apps / Unreal Engine 5)
cmake -S . -B build/sdk -DCMAKE_BUILD_TYPE=Release -DAEROKIT_PROFILE=DESKTOP -DAEROKIT_BUILD_TESTS=OFF
cmake --build build/sdk --config Release
cmake --install build/sdk --config Release --prefix /path/to/aerokit-install
```

```powershell
# Python bindings (from VS Developer Command Prompt on Windows)
.\.venv\Scripts\python.exe -m pip install --no-build-isolation -e .
.\.venv\Scripts\python.exe run_6dof_visual_sim.py --scenario all --backend cpp --no-video
.\.venv\Scripts\python.exe -m pytest tests/test_python_bindings.py -v
```

자세한 연동 가이드(C++20 `find_package(AeroKit)`, Unreal Engine 5, Python, ESP-IDF): [docs/INTEGRATION.md](docs/INTEGRATION.md)

### Stage 3: 임베디드 코어 & UART 단위 테스트 (WSL / Linux)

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

### XIAO ESP32-S3 펌웨어 빌드 & QEMU 스모크 테스트

```powershell
.\Build-XIAO.cmd
```

또는 WSL에서:

```bash
bash firmware/xiao_esp32s3/build.sh --test
```

### 브라우저 3D 샌드박스 (Three.js + Vite)

```bash
cd web/sky-carrier
node --test tests/sim.test.js tests/vision.test.js
npm run dev              # http://127.0.0.1:5173/replay.html
npm run build:portfolio  # GitHub Pages 정적 번들 (dist-portfolio/)
```

---

## 관련 저장소 & 문서

- **문서**: [doc/simulation.md](doc/simulation.md) · [web/sky-carrier/README.md](web/sky-carrier/README.md) · [firmware/xiao_esp32s3/README.md](firmware/xiao_esp32s3/README.md) · [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md) · [runtime/README.md](runtime/README.md) · [README_PX4_SIM.md](README_PX4_SIM.md)
- **브랜치**: 개발 기준 브랜치는 `develop`입니다. 기능 작업은 `develop`에서 `feature/*`를 만들어 진행하고 PR로 통합합니다.
