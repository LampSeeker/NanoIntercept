<div align="center">

# TEST_Guidance

**Embedded Vision-Guided Autonomous Interceptor (`XIAO ESP32-S3` + `Grove Vision AI V2` + `OV5647 160°`)**

초경량 MCU(**Seeed XIAO ESP32-S3**)와 엣지 비전 모듈(**Grove Vision AI V2 + OV5647 160°**)만으로 표적을 탐지·추적·상태 추정·3D 비례항법 유도하는 **힙 할당 0** C++20 자율 요격 파이프라인과 **Three.js + WebAssembly (`core.wasm`)** 인터랙티브 샌드박스입니다.

[라이브 3D 샌드박스](https://lampseeker.github.io/demos/guidance/) · [검증 현황](#검증-현황) · [아키텍처](#시스템-아키텍처) · [설계 결정](#핵심-설계-결정) · [ESP32-S3 실측](#esp32-s3-실측-벤치마크-qemu) · [빌드·테스트](#빌드-및-테스트)

<br/>

<a href="https://lampseeker.github.io/demos/guidance/">
  <img src="web/sky-carrier/public/replay/preview.jpg" alt="Flight Lab 3D interceptor view showing 160° seeker FOV cone, trajectories, and telemetry" width="880" />
</a>

<sub>Flight Lab 3D 뷰 (구버전 레이더 UI 프리뷰) — 클릭하면 실시간 폐루프 샌드박스(<a href="https://lampseeker.github.io/demos/guidance/">lampseeker.github.io/demos/guidance/</a>)로 이동합니다.</sub>

</div>

> **저장소 분리 안내:** Unreal Engine 5.8 서울 상공 아스널 버드·군집 HMARL 시뮬레이터는 **[LampSeeker/SkyCarrier](https://github.com/LampSeeker/SkyCarrier)** 로 커밋 이력을 보존해 분리되었습니다.

---

## 검증 현황

| 계층 | 내용 | 상태 | 근거 |
| :--- | :--- | :---: | :--- |
| **임베디드 코어** | `OCSORTCore` · `TargetInEKFCore` · `GuidanceController3DCore` (`-fno-exceptions -fno-rtti`) | **Verified (Host)** | PC/WSL g++ 단위 테스트, `float`/`double` 30프레임 오차 `2e-6 m/s²` |
| **UART 프로토콜** | `VisionTxBridge` ↔ `VisionUartParser` (`0xAA 0x55`, CRC16-CCITT) | **Verified (Host)** | 정상/분할/노이즈/CRC 오류 테스트 통과 |
| **XIAO ESP32-S3 펌웨어** | ESP-IDF v5.5.7 빌드 + UART1 루프백 + 전체 파이프라인 실행 | **Verified (QEMU)** | `elapsed_us=3,082 µs`, 스택 여유 `5,340 B`, WSL–QEMU 차이 `0.0` |
| **브라우저 샌드박스** | Three.js + `core.wasm`, `Pure Pursuit / PNG / APN`, `160°`/`60°` 이중 시커 콘 | **Sim (Live)** | `node --test` 7/7 통과, [라이브 데모](https://lampseeker.github.io/demos/guidance/) |
| **6-DoF / PX4 연동** | Python·C++ 6-DoF 합성 카메라 시뮬레이션, Gazebo/PX4 브리지 | **Sim** | [doc/simulation.md](doc/simulation.md) · [README_PX4_SIM.md](README_PX4_SIM.md) |
| **실물 보드 시험** | 240 MHz XIAO 실측 주기(Hz), Grove Vision AI V2 실물 UART 송수신 | **Pending HW** | 배선 가이드·송신 브리지 헤더 준비 완료 |

---

## 시스템 아키텍처

```mermaid
flowchart LR
    subgraph Vision["Grove Vision AI V2 (Himax WE2)"]
        CAM["OV5647 160° D-FOV<br/>(30 Hz / ~33 ms)"]
        TX["VisionTxBridge<br/>Top-16 · CRC16-CCITT"]
        CAM --> TX
    end

    subgraph MCU["XIAO ESP32-S3 (guidance_core · Zero Heap)"]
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

### 핵심 모듈

| 모듈 | 경로 | 역할 |
| :--- | :--- | :--- |
| `core_types.hpp` | [src/cpp/core/core_types.hpp](src/cpp/core/core_types.hpp) | `Real`(`float`/`double`), 고정 크기 Eigen 별칭, `GuidanceStatus` 에러 코드, 풀 상수 (`16/16/8`) |
| `OCSORTCore` | [src/cpp/core/ocsort_core.hpp](src/cpp/core/ocsort_core.hpp) | OpenCV 제외, 정적 트랙 풀·링버퍼, 공유 `Q`/`R`, 외부 `affine_3x3` 선택 입력 |
| `TargetInEKFCore` | [src/cpp/core/inekf_core.hpp](src/cpp/core/inekf_core.hpp) | 순수 `SE₂(3)` 우불변 InEKF (`KalmanNet`·`<random>` 제외) |
| `GuidanceController3DCore` | [src/cpp/core/guidance_3d_core.hpp](src/cpp/core/guidance_3d_core.hpp) | 예외 없는 `VectorPNG` / `TPNG`, Range-Free LOS Rate, 회피 가속도, 자세각속도 변환 |
| `VisionUartParser` | [src/cpp/core/vision_uart_parser.hpp](src/cpp/core/vision_uart_parser.hpp) | 1바이트 상태 머신 스트림 파서 및 CRC16-CCITT 검증 |
| `VisionTxBridge` | [firmware/grove_vision_ai_v2/vision_tx_bridge.hpp](firmware/grove_vision_ai_v2/vision_tx_bridge.hpp) | Grove Vision AI V2 측 Top-16 필터링·패킷 인코딩·콜백 송신 브리지 |

---

## 핵심 설계 결정

1. **힙 할당 0 · 예외 0 (`-fno-exceptions -fno-rtti`)**: `std::vector`, `std::map`, `<stdexcept>`, `<random>`, OpenCV, ONNX Runtime을 모두 제거하고 `16 tracks × 16 detections × 8 obs ring` 정적 풀로 구성했습니다. 소형 고정 행렬(`3×3`, `8×8`, `9×9`)만 Eigen 고정 크기 타입을 유지해 가독성과 안정성을 챙겼습니다.
2. **GMC / KalmanNet 분리**: 카메라 영상은 비전 보드에만 있으므로 XIAO 코어에서는 GMC를 제거하고 선택적 `affine_3x3`(미입력 시 항등행렬) 인터페이스만 열어뒀습니다. 학습 가중치가 없는 `KalmanNet`도 제외하고 순수 `TargetInEKFCore`만 올립니다.
3. **`float` 기본 + `double` 패리티 검증**: `-DGUIDANCE_REAL_DOUBLE` 플래그 하나로 동일한 소스를 `double`로 컴파일해 비교하며, 30프레임 기준 오차 `2e-6 m/s²`를 확인했습니다.
4. **이중 보드 바이너리 UART 프로토콜**: `#pragma pack(push, 1)` 기반 가변 패킷(`13 B` 하트비트 ~ `365 B` 풀 프레임), `std::memcpy` 정렬 안전 언패킹, 연속 매직(`0xAA 0xAA 0x55`) 재동기화 및 CRC16-CCITT 체크섬으로 바이트 분할·노이즈 환경에서도 복구합니다.

### 하드웨어 배선 (`921600 bps`, 8N1)

| Grove Vision AI V2 | XIAO ESP32-S3 | 비고 |
| :--- | :--- | :--- |
| UART TX | **D1 (`GPIO_NUM_2`, RX)** | 기본 `VISION_UART_RX_PIN` |
| UART RX | **D0 (`GPIO_NUM_1`, TX)** | 기본 `VISION_UART_TX_PIN` |
| GND | **GND** | 공통 접지 |

상세 SSCMA / Himax WE2 콜백 연동 예시: [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md)

---

## ESP32-S3 실측 벤치마크 (QEMU)

ESP-IDF v5.5.7 / Xtensa GCC 14.4.0 / `8 MB Flash` / `CONFIG_ESP_MAIN_TASK_STACK_SIZE=12288` 기준입니다. 기준선 상세 기록은 [firmware/xiao_esp32s3/MEMORY.md](firmware/xiao_esp32s3/MEMORY.md)에 있습니다.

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

> 위 수치는 QEMU 가상 머신 기준이며, 실물 XIAO ESP32-S3(240 MHz)에서의 주기(Hz)와 Grove Vision AI V2 실물 UART 통신 시험은 별도 검증 대상입니다.

---

## 브라우저 3D 샌드박스 (`web/sky-carrier`)

정적 호스팅(GitHub Pages)만으로 브라우저에서 폐루프 요격 실험이 가능하도록 구성했습니다.

- **2단계 교전 시뮬레이션**: `SEARCHING / INS APPROACH` → `35 m` 이중 영역 시커 콘(`160°` 광각 외곽 + `60°` 고신뢰 중앙 코어) 진입 시 `VISION LOCK (OV5647)` 전환
- **실시간 파라미터 조절**: `Pure Pursuit / PNG / APN`, 항법 상수 `N`, `Camera FOV (60°–160°)`, `Max Vision Range (15–60 m)`, `Edge Latency (0–120 ms)`, `Target Evasion (1.0–4.0 G)`, `Target Speed (20–50 m/s)`
- **WebAssembly 연동**: `core.wasm`이 실제 임베디드 C++ 추적 코어를 브라우저에서 실행 ([상세 문서](web/sky-carrier/README.md) · [포트폴리오 요약](docs/flight-lab-portfolio.md))

---

## 저장소 구조

```text
TEST_Guidance/
├─ src/cpp/core/                 # 힙·예외 없는 C++20 코어 및 UART 프로토콜/파서
├─ firmware/
│  ├─ xiao_esp32s3/              # ESP-IDF 펌웨어, UART1 루프백, MEMORY.md
│  └─ grove_vision_ai_v2/        # Himax WE2 / SSCMA 송신 브리지 헤더 및 배선 가이드
├─ web/sky-carrier/              # Three.js + core.wasm 실시간 3D 요격 샌드박스
├─ guidance_pipeline/            # Python 참조 구현 (모듈 1~4 및 6-DoF 시뮬레이터)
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

### 3. 브라우저 3D 샌드박스 (Three.js + Vite)

```bash
cd web/sky-carrier
node --test tests/sim.test.js tests/vision.test.js
npm run dev              # http://127.0.0.1:5173/replay.html (요격 샌드박스)
npm run build:portfolio  # GitHub Pages 정적 번들 (dist-portfolio/)
```

### 4. Python 참조 시뮬레이션 & 테스트

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
node --test tests/board_lab.test.cjs
```

---

## 관련 문서 & 브랜치 운영

- **분리된 저장소**: [LampSeeker/SkyCarrier](https://github.com/LampSeeker/SkyCarrier) (UE 5.8 서울 상공 아스널 버드·군집 HMARL)
- **문서**: [doc/simulation.md](doc/simulation.md) · [firmware/xiao_esp32s3/README.md](firmware/xiao_esp32s3/README.md) · [firmware/grove_vision_ai_v2/README.md](firmware/grove_vision_ai_v2/README.md) · [runtime/README.md](runtime/README.md) · [README_PX4_SIM.md](README_PX4_SIM.md)
- **브랜치**: 개발 기준 브랜치는 `develop`입니다. 기능 작업은 `develop`에서 `feature/*`를 만들어 진행하고 PR로 통합합니다.
