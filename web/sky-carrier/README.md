# 상공 기지

React Three Fiber와 Rapier로 만든 독립 브라우저 게임 데모다. 비행하는 항모의 전경을 보거나 3인칭 시점에서 갑판을 탐색하고, 세 대의 가상 드론을 상대로 실드 훈련을 실행할 수 있다.

```powershell
npm.cmd --prefix web/sky-carrier ci
npm.cmd --prefix web/sky-carrier run dev
```

[로컬 데모](http://127.0.0.1:5173/)에서 **갑판 탐색**을 누른다. `W A S D`는 이동, `Shift`는 달리기, `Space`는 점프, `C`는 카메라 전환이다. 방향키로 항모의 방위와 고도를 바꾸고, `Q/R`로 감속하거나 가속한다. **훈련 시작**을 누르면 항모가 자동으로 실드를 가동한다. **자동 방어**를 끄고 `E`로 직접 가동할 수도 있다.

- React Three Fiber가 카메라와 월드를 렌더링한다. 기본 **성능 우선** 모드는 해상도 배율 1에서 직접 렌더링한다. 상단 버튼을 눌러 **화질 우선**으로 바꾸면 N8AO와 Bloom을 적용하고 화면 배율을 최대 1.5배로 늘린다.
- Rapier WASM이 플레이어 캡슐, 갑판과 난간의 충돌을 계산한다. 항모 기준 좌표계에서 갑판은 고정된다. 장면은 입력으로 갱신한 항모 방위와 위치를 지형과 카메라에 적용한다.
- 비행 화면 구성은 [Web Flight Simulator](https://github.com/dimartarmizi/web-flight-simulator)의 외부 시점과 계기를 참고했다. 지형은 좌표로부터 절차적으로 생성한다.
- **로컬 FBX 열기**로 보유한 원본 모델의 외형을 불러올 수 있다. 길이를 자동 정규화하고 기본 갑판 아래에 정렬한다. 충돌은 기본 갑판과 난간을 사용한다. 분리된 텍스처가 필요한 FBX는 텍스처가 빠질 수 있다.
- 기본 외형과 캐릭터는 절차적으로 생성했다. 항모 한 척을 탐색하는 수직 단면으로 구성했다.

`npm.cmd --prefix web/sky-carrier run build`로 배포 파일을 생성한다. WebGPU/TSL, ecctrl, BVH, KTX2/Draco는 이후 렌더러 전환이나 대형 에셋 도입이 필요할 때 검토할 수 있다.

## 비행 리플레이

[flight.html](http://127.0.0.1:5173/flight.html)은 에어쇼 비행 기록을 돌려보는 뷰어다. 편대 4대, 여객기, 경비행기, 글라이더의 4분 비행을 [flights.js](src/flight/flights.js)의 구간 목록(직진, 선회, 공중제비)에서 만든다. 기울기와 하중(G)은 경로의 가속도로 계산한다.

- 카메라: `1` 추적, `2` 궤도, `3` 자유(WASD, Q/E, Shift), `4` 지상, `5` 1인칭
- 재생: `Space`, `←`/`→` 5초 이동, 0.25~8배속, 타임라인의 기동 이름을 누르면 해당 장면으로 이동
- `[`/`]` 또는 정보 박스를 눌러 기체 선택, `H`로 화면 정리
- 하늘과 조명: [Table Mountain 2 (Pure Sky)](https://polyhaven.com/a/table_mountain_2_puresky) 4K HDRI(CC0, 19MB)가 배경과 반사광을 맡는다. 방향광과 안개 색은 이 HDRI에서 잰 값이다. HDRI를 바꾸면 [scene.js](src/flight/scene.js)의 `HDRI_SUN`, `SUN`, `SUNLIGHT`, `HAZE`, `SUN_HAZE`도 다시 맞춰야 한다.
- 후처리: N8AO, Bloom, Vignette, ACES 톤매핑, SMAA. 프레임이 밀리면 해상도를 낮추면서 N8AO를 끈다.
- 검사: 이 폴더에서 `node --test tests/flight.test.js tests/cessna.test.js tests/drone.test.js tests/quality.test.js`

**세스나 조종**을 누르면 세스나 172를 최대 4분 동안 조종한다. `W`/`S` 기수 내림/올림, `A`/`D` 좌우 회전, `Q`/`E` 방향타, `Shift` 가속, `Ctrl` 또는 `Z` 감속이다. 브라우저의 `Ctrl+W`(탭 닫기)는 막을 수 없어서 조종 중에는 닫기 전에 확인 창을 띄운다. 자유 카메라에서는 이 키들이 카메라를 움직이고, 기체에는 조종 입력이 들어가지 않는다. 누르는 동안 계속 돌기 때문에 한 바퀴 회전과 공중제비도 된다. 키를 놓으면 회전이 멈추고, 수평에 가까울 때만(30° 이내) 천천히 수평으로 돌아온다. 터치 화면에는 조종 버튼이 나온다. 활주로 밖의 지면에 닿으면 비행이 끝나고 그 자리에서 멈춘다. 조종 버튼을 다시 누르면 새로 시작한다.

비행역학은 [JSBSim](https://github.com/JSBSim-Team/jsbsim)의 WebAssembly 빌드([@0x62/jsbsim-wasm](https://www.npmjs.com/package/@0x62/jsbsim-wasm))가 초당 120번 계산한다. [cessna.js](src/flight/cessna.js)가 키 입력과 좌표를 연결하고, 기체 데이터는 [c172p](src/flight/c172p/README.md)에 있다. 다른 기체는 미리 정한 경로를 날며 JSBSim을 쓰지 않는다.

### FPV 드론

**FPV 드론 조종**은 iFlight Nazgul Evoque F5 V2(6S)의 모터와 프레임에 무게를 1.3 kg으로 설정한 기체다. [drone.js](src/flight/drone.js)가 계산한다. JSBSim은 쓰지 않는다. 키는 세스나와 같고, 실제 FPV처럼 키를 놓아도 기울기가 유지되는 아크로 모드다.

| 값 | 출처 |
|---|---|
| 이륙 중량 1.3 kg | 직접 정한 값. 원래 제품은 695 g이다 |
| 휠베이스 223 mm, 배터리 1480 mAh | [iFlight 제품 페이지](https://shop.iflight.com/Nazgul-Evoque-F5-V2-6S-O4-HD-Pro2260) |
| 모터당 추력 564 g(50%) ~ 1678 g(100%), 전류 7.02 A(50%) | [XING2 2207 1750KV 시험표](https://shop.iflight.com/XING2-2207-4S-6S-FPV-Motor-Unibell-Black-for-Nazgul-Evoque-F5-pro1610), Nazgul F5 프로펠러 |
| 최고 속도 100~120 km/h | 직접 정한 값. 공기저항을 여기에 맞췄다 |
| 관성 모멘트, 선형 항력, 프로펠러 토크 | 비슷한 크기의 기체 값([arXiv 2202.10796](https://arxiv.org/abs/2202.10796)). 관성은 무게 비율로 조정했다 |
| 모터 반응 시간 39.1 ms | 비슷한 크기의 기체 값([arXiv 2307.06100](https://arxiv.org/abs/2307.06100)) |

50% 아래 추력은 시험표를 연장한 추정값이다. 전류는 추력의 1.5제곱에 비례한다고 보고 계산하며, 배터리를 다 쓰면 모터가 멈춘다. 배터리 전압 강하, 프로펠러 후류, 바람, 나무 충돌은 계산하지 않는다.

`npm run build:pages`는 이 페이지만 `dist-pages/`에 만든다. `develop`에 푸시하면 [pages.yml](../../.github/workflows/pages.yml)이 GitHub Pages로 배포한다.

## Flight Lab

The [Flight Lab](http://127.0.0.1:5173/replay.html) combines a scripted radar exercise with an independent C++ sensor bench. A fictional missile-shaped interceptor follows the cyan trail, and the target drone follows the dashed orange trail. The line of sight, cue, range, closing velocity, and contact feedback use authored animation positions. **View Event** jumps to the approach before the simulated contact.

The exercise opens at launch. The drone approaches the center rings in a descending and climbing S-curve. Its distance to the launch point decreases throughout the replay. The orange wireframe is the scripted target. The cyan box holds each camera sample until the next one arrives. The 160° cone assumes a circular field of view with an 80° half-angle. Its displayed length varies with zoom and scene scale. The lens model omits distortion and cropping.

Open **HW & SIM Params** to adjust camera FPS and latency. The bundled JSON contains 20 Hz synthetic tracking frames and no measured inference timing, so the HUD marks the 30 FPS and 33 ms defaults as **SIM**. Optional version 1 replay metadata such as `"inference": { "fps": 24, "latencyMs": 44.5 }` supplies the values marked **FILE**. The sliders accept 1–120 FPS and 0–500 ms. Sample age includes pipeline delay and time spent waiting for the next tick.

Open **Edge Benchmarks** to inspect the simulated detection offset and the separate C++ reference and estimate plots. These plots use the bench coordinate frame and do not measure on-board throughput. Press **Esc** to close either drawer.

Chase frames both aircraft. Drag or zoom to override it, or select **Chase** again to resume framing. The viewer also has orbit and sensor views. Press **Space** to play and the arrow keys to step frame by frame. Purple spans on the timeline mark sensor dropout.

Select **Draw Path** to sketch a custom 3D route on the same grid. Set the altitude for each waypoint, click the grid or enter X/Z coordinates, then choose **Play Path** to move a marker along the route at the selected preview speed. Switch back to the exercise to continue its replay. The exercise has a separate playback multiplier up to 4×.

The confidence, observation weight and occlusion sliders rerun the existing WebAssembly sensor bench on synthetic detections. The bench streams its input through the UART parser, OC-SORT, and InEKF. Its track coverage and error graph reflect the recomputed output while the scripted radar exercise follows its own timeline.

WSL에서 Eigen 헤더와 C++20 컴파일러가 설치돼 있으면 기본 기록을 다시 생성할 수 있다.

```powershell
wsl --exec bash tools/build_flight_replay.sh
```

Emscripten SDK 4.0.23 환경에서 `bash tools/build_flight_replay.sh --wasm`을 실행하면 브라우저 코어도 다시 생성할 수 있다. `npm.cmd --prefix web/sky-carrier run build:portfolio`는 배포용 데모만 `dist-portfolio/`에 생성한다. [포트폴리오용 Markdown](../../docs/flight-lab-portfolio.md)

**Load Replay** accepts the same JSON format for the sensor bench. Each `frames` entry has a frame ID (`id`), elapsed seconds (`t`), detection and track counts (`det`, `tracks`), track ID (`lock`, or `-1`), reference and estimated positions (`truth`, `estimate`, in meters), acceleration vector (`a`, in m/s²), and status (`status`). During tracking gaps, the estimate, acceleration and status are `null`. The file records total parser errors as `crcErrors` and `lengthErrors`.

Run `node --test web/sky-carrier/tests/vision.test.js` from the repository root to check the approach, angle boundary and sample timing.

Camera framing, lighting and selective bloom follow the [Three.js Awesome Graphics Agent Skills](https://github.com/scottstts/Threejs-Awesome-Graphics-Agent-Skills).
