<div align="center">

# TEST_Guidance

**Embedded Vision-Guided Autonomous Interceptor (`XIAO ESP32-S3` + `Grove Vision AI V2` + `OV5647 160°`)**

온보드 비전(**Grove Vision AI V2 + OV5647 160°**)과 초경량 MCU(**Seeed XIAO ESP32-S3**)만으로 표적을 탐지·추적·상태 추정·3D 비례항법 유도하는 **힙 할당 0** C++20 자율 요격 파이프라인과 **Three.js + WebAssembly (`core.wasm`)** 인터랙티브 샌드박스입니다.

[라이브 3D 샌드박스](https://lampseeker.github.io/demos/guidance/) · [임베디드 코어](#임베디드-코어-아키텍처) · [실측 벤치마크](#esp32-s3-실측-벤치마크-qemu) · [빌드·테스트](#빌드-및-테스트) · [분리된 SkyCarrier 저장소](https://github.com/LampSeeker/SkyCarrier)

</div>

> **저장소 분리 안내:** Unreal Engine 5.8 다중 에이전트 강화학습·군집 제어 시뮬레이터(**SkyCarrier / 아스널 버드**)는 별도 저장소 **[LampSeeker/SkyCarrier](https://github.com/LampSeeker/SkyCarrier)** 로 이력 보존 분리되었습니다.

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
        PX4["PX4 / ROS 2 Bridge<br/>6-DoF Simulation"]
    end

    MCU -.-> PC
    MCU -.-> WASM
    Sim -.-> OUT
```

---

## Key Features

- **Heap-Free · Exception-Free C++20 Core (`src/cpp/core/`)**: OpenCV·ONNX Runtime·`<random>`·`<stdexcept>`·`std::vector`/`std::map` 제거, 고정 크기 Eigen(`float` 기본, `-DGUIDANCE_REAL_DOUBLE`로 `double` 비교 가능)
- **Dual-Board Binary UART Protocol**: `#pragma pack(push, 1)` 가변 패킷(`13 B` 하트비트 ~ `365 B` 풀 프레임), `std::memcpy` 정렬 안전 언패킹, 연속 매직(`0xAA 0xAA 0x55`) 재동기화 및 CRC16-CCITT 검증
- **Real-Time 3D Interception Sandbox (`web/sky-carrier/replay.html`)**: 2단계 교전(`SEARCHING / INS APPROACH` → `35 m` 이중 영역 `160°`/`60°` 시커 콘 진입 시 `VISION LOCK`), `Pure Pursuit / PNG / APN`, `FOV(60°–160°)`, `Max Vision Range(15–60 m)`, `Edge Latency(0–120 ms)`, `Target Evasion(1.0–4.0 G)` 실시간 실험 ([라이브](https://lampseeker.github.io/demos/guidance/) · [문서](docs/flight-lab-portfolio.md))
- **6-DoF & PX4 / ROS 2 Simulation**: Python·C++ 병행 구현 및 Docker 기반 재현 환경 ([문서](doc/simulation.md) · [PX4](README_PX4_SIM.md))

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

### Python 테스트

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
node --test tests/board_lab.test.cjs
```

---

## 관련 저장소 & 문서

| 경로 | 내용 |
| :--- | :--- |
| [LampSeeker/SkyCarrier](https://github.com/LampSeeker/SkyCarrier) | 분리된 UE 5.8 서울 상공 아스널 버드·군집 HMARL 시뮬레이터 |
| [doc/simulation.md](doc/simulation.md) | Python·C++ 인식, 추적, 상태 추정, 6-DoF 시뮬레이션 |
| [web/sky-carrier/README.md](web/sky-carrier/README.md) | Three.js / Flight Lab 브라우저 데모 |
| [firmware/xiao_esp32s3/README.md](firmware/xiao_esp32s3/README.md) | XIAO ESP32-S3 보드 실험 및 QEMU 부팅 확인 |
| [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md) | Grove Vision AI V2 배선 및 SSCMA/WE2 콜백 연동 |
| [runtime/README.md](runtime/README.md) | Docker 실행 환경과 외부 의존성 |
| [README_PX4_SIM.md](README_PX4_SIM.md) | Gazebo와 PX4 / ROS 2 연동 환경 |
| [docs/flight-lab-portfolio.md](docs/flight-lab-portfolio.md) | Flight Lab 포트폴리오 요약 |

## 브랜치 운영

개발 기준 브랜치는 `develop`입니다. 기능 작업은 `develop`에서 `feature/*`를 만들어 진행하고 PR로 통합합니다.
