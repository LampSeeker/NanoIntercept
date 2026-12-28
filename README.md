<div align="center">

# TEST_Guidance

**Vision-Based Autonomous C-UAS Interceptor & Multi-Agent Flight Lab**

온보드 비전(**Grove Vision AI V2 + OV5647 160°**)과 초경량 MCU(**Seeed XIAO ESP32-S3**)만으로 표적을 탐지·추적·상태 추정·3D 비례항법 유도하는 자율 요격 파이프라인과, **Three.js / WebAssembly**, **Unreal Engine 5.8 (SkyCarrier)**, **PX4 / ROS 2** 검증 환경을 담은 프로젝트입니다.

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.5.7-E7352C?logo=espressif&logoColor=white)
![Hardware](https://img.shields.io/badge/MCU-XIAO%20ESP32--S3-00D8FF)
![Vision](https://img.shields.io/badge/Vision-Grove%20AI%20V2%20%2F%20OV5647%20160%C2%B0-32FF64)
![Three.js](https://img.shields.io/badge/Web-Three.js%20%2B%20WASM-black?logo=threedotjs&logoColor=white)
![Unreal Engine](https://img.shields.io/badge/Sim-Unreal%20Engine%205.8-313131?logo=unrealengine&logoColor=white)
![PX4](https://img.shields.io/badge/Autopilot-PX4%20%2F%20ROS%202-FF6B00)
[![GitHub Pages](https://img.shields.io/badge/Demo-Live%20on%20Pages-2ea44f?logo=github)](https://lampseeker.github.io/TEST_Guidance/)

[브라우저 데모](https://lampseeker.github.io/TEST_Guidance/) · [임베디드 코어 & UART](#임베디드-코어-아키텍처) · [실측 메모리·성능](#esp32-s3-실측-벤치마크-qemu) · [SkyCarrier 편대 실험](#skycarrier-편대-실험-ue-58) · [빌드·테스트](#빌드-및-테스트)

</div>

---

## Live Demos & Visualizations

### 1. 브라우저 3D 비행 & 실시간 요격 샌드박스 (설치 불필요)

[![세스나 172를 조종해 선회하는 화면. 속도, 고도, 하중, 양력, 항력이 함께 표시된다](web/sky-carrier/preview.webp)](https://lampseeker.github.io/TEST_Guidance/)

- **[▶ 비행 시작하기 (`flight.html`)](https://lampseeker.github.io/TEST_Guidance/)** — JSBSim 기반 세스나 172와 실측 모터 데이터 기반 5인치 FPV 드론을 브라우저에서 직접 조종
- **3D 요격 샌드박스 & C++ WASM 센서 벤치 (`replay.html`)** — `Pure Pursuit / PNG / APN`, `Camera FOV (60°–160°)`, `Max Vision Range (15–60 m)`, `Edge AI Latency (0–120 ms)`, `Target Evasion G (1.0–4.0 G)`를 실시간 조절하며 폐루프 요격 및 `core.wasm` 추정 오차 검증 ([실행·정적 빌드](web/sky-carrier/README.md#flight-lab) · [포트폴리오 문서](docs/flight-lab-portfolio.md))

### 2. 멀티 에이전트 편대 통신 단절 비교 (Unreal Engine 5.8)

![통신이 끊긴 같은 코스에서 새 정책은 장애물을 통과하고 기존 정책은 접촉하는 장면](unreal/SkyCarrier/Tests/policies/formation/comparison.png)

[SkyCarrier 설치와 조작](unreal/SkyCarrier/README.md) · [비행 비교 재생](unreal/SkyCarrier/Tests/policies/formation/replay.html) · [평가 데이터](unreal/SkyCarrier/Tests/policies/formation/holdout.csv) · [Python·C++ 실험](doc/simulation.md)

---

## Problem & Solution

- **문제**: GPS 거부·RF 침묵 환경의 소형 고속 FPV 표적은 외부 좌표 공유나 대형 연산 보드 없이, 제한된 SRAM(수백 KB)·저해상도 광각 카메라·33ms 추론 지연 환경에서 스스로 포착·유도해야 합니다.
- **해결**:
  1. **연산 분담**: 영상 추론은 **Grove Vision AI V2 (Himax WE2)**가 담당하고, `921600 bps` 바이너리 UART(`0xAA 0x55` + CRC16-CCITT)로 바운딩 박스만 **XIAO ESP32-S3**에 전송합니다.
  2. **정적 메모리 C++20 코어 (`src/cpp/core/`)**: OpenCV·ONNX·예외(`-fno-exceptions`)·RTTI(`-fno-rtti`)·힙 할당을 모두 제거해, 고정 크기 Eigen 행렬과 `16 × 8` 정적 링버퍼만으로 **OC-SORT → InEKF → 3D 비례항법 유도**를 실행합니다.
  3. **동일 코어 다중 검증**: 같은 알고리즘을 PC 단위 테스트(`float`/`double` 정합성), ESP32-S3 QEMU, 브라우저 WebAssembly(`core.wasm`), Unreal Engine 5.8, PX4/ROS 2 환경에서 교차 검증합니다.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Vision["Grove Vision AI V2 (Himax WE2)"]
        CAM["OV5647 160° D-FOV<br/>(30 Hz / ~33 ms)"]
        TX["VisionTxBridge<br/>Top-16 · CRC16-CCITT"]
        CAM --> TX
    end

    subgraph MCU["XIAO ESP32-S3 (guidance_core, Zero Heap)"]
        RX["VisionUartParser<br/>1-byte State Machine"]
        TRK["OCSORTCore<br/>16 tracks × 8 ring"]
        EKF["TargetInEKFCore<br/>SE₂(3) Pure InEKF"]
        GUID["GuidanceController3DCore<br/>Vector PNG / TPNG"]
        RX --> TRK --> EKF --> GUID
    end

    TX -- "UART1 · 921600 bps (8N1)" --> RX
    GUID --> OUT["a_cmd · thrust_des · omega_des"]

    subgraph Sim["Simulation & Verification"]
        PC["PC/WSL g++ Unit Tests<br/>(float vs double parity)"]
        WASM["Three.js + core.wasm<br/>Interactive Sandbox"]
        UE["Unreal Engine 5.8<br/>SkyCarrier Formation Lab"]
        PX4["PX4 / ROS 2 Bridge<br/>6-DoF Simulation"]
    end

    MCU -.-> PC
    MCU -.-> WASM
    Sim -.-> OUT
```

---

## Key Features

- **Heap-Free · Exception-Free Core (`src/cpp/core/`)**: OpenCV·ONNX Runtime·`<random>`·`<stdexcept>`·`std::vector`/`std::map` 제거, 고정 크기 Eigen(`float` 기본, `-DGUIDANCE_REAL_DOUBLE`로 `double` 비교 가능)
- **Dual-Board Binary UART Protocol**: `#pragma pack(push, 1)` 가변 패킷(`13 B` 하트비트 ~ `365 B` 풀 프레임), `std::memcpy` 정렬 안전 언패킹, 연속 매직(`0xAA 0xAA 0x55`) 재동기화 및 CRC16-CCITT 검증
- **Two-Phase Real-Time 3D Sandbox (`web/sky-carrier/replay.html`)**: 중간 관성 접근(`SEARCHING / INS APPROACH`) → `35 m` 이중 영역 `160°`/`60°` 시커 콘 진입 시 종말 비전 락(`VISION LOCK`), `3.5G–4.0G` 회피 FPV 드론 상대 실시간 `Pure Pursuit / PNG / APN` 실험
- **Unreal Engine 5.8 SkyCarrier**: 통신 단절·재합류, 대형 선택, 분산 측량, 단일/양측 모함 방어 계층형 강화학습 실험
- **6-DoF & PX4/ROS 2 Simulation**: Python·C++ 병행 구현 및 Docker 기반 재현 환경

---

## Technology Stack

| Layer | Technologies |
| :--- | :--- |
| **Embedded MCU** | Seeed XIAO ESP32-S3, ESP-IDF v5.5.7 (Xtensa GCC 14.4.0), FreeRTOS, QEMU |
| **Edge Vision** | Grove Vision AI V2 (Himax WE2), OV5647 160° D-FOV, `VisionTxBridge` |
| **Core Autonomy** | C++20 (`-fno-exceptions -fno-rtti -ffp-contract=off`), Eigen3 (fixed-size), OC-SORT, SE₂(3) InEKF, 3D PNG/APN |
| **Wire Protocol** | Binary UART1 (`921600 bps`, 8N1), `#pragma pack(push, 1)`, CRC16-CCITT (`0x1021`) |
| **Web / Portfolio** | Three.js, Vite, WebAssembly (`core.wasm`), JSBSim, GitHub Pages |
| **High-Fidelity Sim** | Unreal Engine 5.8 (SkyCarrier), Cesium, PX4 / ROS 2, Python 3, OpenCV |

---

## 임베디드 코어 아키텍처

| 모듈 | 경로 | 역할 |
| :--- | :--- | :--- |
| `core_types.hpp` | [src/cpp/core/core_types.hpp](src/cpp/core/core_types.hpp) | `Real`(`float`/`double`), 고정 행렬 별칭, `GuidanceStatus` 에러 코드, 풀 상수 (`16/16/8`) |
| `OCSORTCore` | [src/cpp/core/ocsort_core.hpp](src/cpp/core/ocsort_core.hpp) | OpenCV 제외, 정적 트랙 풀·링버퍼, 공유 `Q`/`R`, 외부 `affine_3x3` 선택 입력 |
| `TargetInEKFCore` | [src/cpp/core/inekf_core.hpp](src/cpp/core/inekf_core.hpp) | 순수 SE₂(3) InEKF (`KalmanNet`·`<random>` 제외) |
| `GuidanceController3DCore` | [src/cpp/core/guidance_3d_core.hpp](src/cpp/core/guidance_3d_core.hpp) | 예외 없는 `VectorPNG` / `TPNG`, Range-Free LOS Rate, 회피 가속도, 자세각속도 변환 |
| `VisionUartParser` | [src/cpp/core/vision_uart_parser.hpp](src/cpp/core/vision_uart_parser.hpp) | 1바이트 상태 머신 스트림 파서 및 CRC16-CCITT 검증 |
| `VisionTxBridge` | [firmware/grove_vision_ai_v2/vision_tx_bridge.hpp](firmware/grove_vision_ai_v2/vision_tx_bridge.hpp) | Grove Vision AI V2 측 Top-16 필터링·패킷 인코딩·콜백 송신 브리지 |

### 하드웨어 배선 (`921600 bps`, 8N1)

| Grove Vision AI V2 | XIAO ESP32-S3 | 비고 |
| :--- | :--- | :--- |
| UART TX | **D1 (`GPIO_NUM_2`, RX)** | 기본 `VISION_UART_RX_PIN` |
| UART RX | **D0 (`GPIO_NUM_1`, TX)** | 기본 `VISION_UART_TX_PIN` |
| GND | **GND** | 공통 접지 |

상세 연동 예시: [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md)

---

## ESP32-S3 실측 벤치마크 (QEMU)

ESP-IDF v5.5.7 / Xtensa GCC 14.4.0 / `8 MB Flash` / `CONFIG_ESP_MAIN_TASK_STACK_SIZE=12288` 기준 실측치입니다 ([기준선 보고서](firmware/xiao_esp32s3/MEMORY.md)).

| 항목 | 기본 앱 (기준선) | 코어 + UART1 통합 후 | 비고 |
| :--- | ---: | ---: | :--- |
| 앱 바이너리 (`.bin`) | 162,560 B | **275,968 B** (`0x43600`) | 1 MB 앱 파티션 **74% 여유** |
| 공유 D/IRAM 사용 | 54,307 B | **107,955 B** | **233,805 B 남음 (31.6%)** |
| `.bss` | 2,160 B | **50,544 B** | 정적 풀 반영 (힙 할당 0) |
| 내부 8-bit 힙 여유 (QEMU) | 391,560 B | **328,532 B** | 최대 연속 블록 **262,144 B** |
| 메인 태스크 스택 최소 여유 | 2,444 B | **5,340 B** | 12 KB 스택 기준 |
| 1프레임 루프백 시간 (`elapsed_us`) | — | **3,223 µs** | QEMU 단일 트랙 + `printf` 포함 |
| 객체 크기 (`float`, 32-bit Xtensa) | — | `OCSORTCore` **46,232 B** · `InEKF` **816 B** · `Ctrl` **36 B** · `Parser` **384 B** | — |
| `float` vs `double` 오차 (30프레임) | — | **`2e-6 m/s²`** | WSL–QEMU 차이 `0.0` |

> 실물 XIAO ESP32-S3(240 MHz)에서의 주기(Hz) 및 Grove Vision AI V2 실물 UART 통신 시험은 별도 단계로 남아 있습니다.

---

## SkyCarrier 편대 실험 (UE 5.8)

같은 시드 512개를 기본·확장 조건에서 각각 평가했습니다. 일시 단절 실험에서는 통신 복구 후 평균 상대 위치 오차가 1초 연속 10 m 미만이 되어야 재합류로 판정합니다.

| 일시 단절 실험 | 통과 횟수 | 평균 재합류 시간 | 최소 장애물 여유 |
| :--- | ---: | ---: | ---: |
| 기존 협동 정책 | 454 / 1,024 | 2.81초 | −49.52 m |
| 경고 기억과 회피 규칙을 적용한 초기 정책 | 1,024 / 1,024 | 3.01초 | 20.51 m |
| 160세대 중 검증 손실이 가장 낮은 140세대 | 1,024 / 1,024 | 2.71초 | 17.62 m |

- **편대 실행**: `.\Start-SkyCarrier.cmd -FormationLab -FormationOutage` (`5/6` 비교, `7/8/9` 차단 모드, `Space`/`R`/`N`/`H`)
- **대형 선택 & 자리 배정**: `.\Start-SkyCarrier.cmd -FormationLab -FormationChoice` ([문서](unreal/SkyCarrier/Tests/FormationChoice.md) · [리플레이](unreal/SkyCarrier/Tests/policies/choice/replay.html))
- **분산 측량**: `.\Start-SkyCarrier.cmd -FormationLab -SurveyTeam` ([문서](unreal/SkyCarrier/Tests/SurveyTeam.md) · [리플레이](unreal/SkyCarrier/Tests/policies/survey/replay.html))
- **모함 방어 / 계층형 학습 / 1대1 항모전**: `Start-SkyCarrier-Hierarchy.cmd` (`-Duel`), `Start-SkyCarrier-Fleet.cmd` ([상세 안내](unreal/SkyCarrier/README.md#단일-모함-방어와-계층형-학습))
- **데이터**: [시드별 기록](unreal/SkyCarrier/Tests/policies/formation/holdout-episodes.csv) · [학습 곡선](unreal/SkyCarrier/Tests/policies/formation/resilient-train.csv) · [정적 리플레이](unreal/SkyCarrier/Tests/policies/formation/replay.html)

---

## 빌드 및 테스트

### 임베디드 코어 & UART 단위 테스트 (WSL / Linux)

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

### 브라우저 샌드박스 (Three.js + Vite)

```bash
cd web/sky-carrier
node --test tests/sim.test.js tests/vision.test.js
npm run dev              # http://127.0.0.1:5173/replay.html (샌드박스) · /flight.html (비행)
npm run build:portfolio  # GitHub Pages 정적 번들 (dist-portfolio/)
```

### Python / Unreal 회귀 테스트

```powershell
.\unreal\SkyCarrier\Tests\run.cmd
.\unreal\SkyCarrier\Tests\train_formation.cmd
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
node --test tests/board_lab.test.cjs
```

---

## 문서 바로가기

| 경로 | 내용 |
| :--- | :--- |
| [doc/simulation.md](doc/simulation.md) | Python·C++ 인식, 추적, 상태 추정, 6-DoF 시뮬레이션 |
| [web/sky-carrier/README.md](web/sky-carrier/README.md) | React Three Fiber / Flight Lab 브라우저 데모 |
| [firmware/xiao_esp32s3/README.md](firmware/xiao_esp32s3/README.md) | XIAO ESP32-S3 보드 실험 및 QEMU 부팅 확인 |
| [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md) | Grove Vision AI V2 배선 및 SSCMA/WE2 콜백 연동 |
| [runtime/README.md](runtime/README.md) | Docker 실행 환경과 외부 의존성 |
| [README_PX4_SIM.md](README_PX4_SIM.md) | Gazebo와 PX4 / ROS 2 연동 환경 |
| [docs/flight-lab-portfolio.md](docs/flight-lab-portfolio.md) | Flight Lab 포트폴리오 요약 |

## 브랜치 운영

개발 기준 브랜치는 `develop`입니다. 기능 작업은 `develop`에서 `feature/*`를 만들어 진행하고 PR로 통합합니다. 배포 준비는 `release/*`, 긴급 수정은 `hotfix/*`에서 진행하며 배포 이력은 `main`에 보관합니다.
