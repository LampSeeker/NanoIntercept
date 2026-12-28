# Repository Split Plan: `SkyCarrier` vs `TEST_Guidance`

> **For agentic workers:** Execute step-by-step only after user confirms the new repo name (`LampSeeker/SkyCarrier`) and approves the plan.

**Goal:** Split the **UE 5.8 Multi-Agent RL / HMARL / Swarm** project (`SkyCarrier`) out of `TEST_Guidance` into its own standalone repository (`LampSeeker/SkyCarrier`), leaving `TEST_Guidance` cleanly focused on **Embedded Vision-Guided Interception (`XIAO ESP32-S3 + Grove Vision AI V2 + OV5647 160°`)**.

## Dependency Audit (Verified)

- Tracked files: `unreal/SkyCarrier/` = **324 files**; `src/`, `firmware/`, `web/`, `doc/`, `docs/`, `tests/` = **133 files**.
- **Exact cross-boundary coupling found (ONLY 1 dependency):**
  - `unreal/SkyCarrier/Source/SkyCarrier/SkyCarrier.Build.cs:10`: `PrivateIncludePaths.Add(... "../../../../src/cpp")`
  - `unreal/SkyCarrier/Source/SkyCarrier/TargetTracker.cpp:6`: `#include "module3_inekf_kalmannet.cpp"`
- All other `../../` references resolve *inside* `unreal/SkyCarrier/Tests/policies/...` and `../ThirdParty/entt`.
- Note: `Start-SkyCarrier.cmd`, `Start-SkyCarrier-Fleet.cmd`, and `Start-SkyCarrier-Hierarchy.cmd` live at repo root and point to `%~dp0unreal\SkyCarrier\SkyCarrier.uproject`.

## Target Repository Boundaries

| Repo | Contents | Primary Theme |
| :--- | :--- | :--- |
| **`LampSeeker/SkyCarrier`** (new) | `unreal/SkyCarrier/` (promoted to root or kept as `SkyCarrier.uproject`), `Start-SkyCarrier*.cmd` (updated paths), `Source/ThirdParty/guidance/module3_inekf_kalmannet.{hpp,cpp}`, `takeoff.mp4`/`intercept.mp4`, SkyCarrier-focused `README.md` | UE 5.8 · HMARL · Swarm & Formation Control · Comms Outage/Rejoin |
| **`LampSeeker/TEST_Guidance`** (existing) | `src/cpp/core/`, `src/cpp/`, `firmware/xiao_esp32s3/`, `firmware/grove_vision_ai_v2/`, `tests/`, `web/sky-carrier/` (guidance sandbox / WASM bench), `doc/`, `docs/`, `Build-XIAO.cmd` | XIAO ESP32-S3 · Grove Vision AI V2 · Zero-Heap C++20 · UART1 CRC16 · Three.js `core.wasm` |

---

## Step-by-Step Execution Plan

### Step 1: Commit Current `SkyCarrier` HUD & `F6` Chase Cam Changes First
- Commit the already-built `SkyGame.h`, `SkyGame.cpp` (`HMARL 전술 정책 추론` showcase HUD + `F5` debug toggle), and `Carrier.h`, `Carrier.cpp` (`F6` Ace Combat drone chase cam, `F7` carrier return) in `TEST_Guidance` before splitting so nothing is lost.

### Step 2: Create Standalone `SkyCarrier` Working Tree & Decouple `TargetInEKF`
- Create a new folder `C:\WorkSpace\Project\SkyCarrier` (or `git subtree split -P unreal/SkyCarrier -b split/skycarrier` to preserve git history!).
- Copy `src/cpp/module3_inekf_kalmannet.hpp` and `src/cpp/module3_inekf_kalmannet.cpp` into `Source/ThirdParty/guidance/`.
- Update `Source/SkyCarrier/SkyCarrier.Build.cs:10`:
  - From: `../../../../src/cpp`
  - To: `../ThirdParty/guidance`
- Copy & adjust `Start-SkyCarrier.cmd`, `Start-SkyCarrier-Fleet.cmd`, `Start-SkyCarrier-Hierarchy.cmd` so `PROJECT=%~dp0SkyCarrier.uproject` (if promoted to root).
- Add a clean `.gitignore` (`Binaries/`, `Intermediate/`, `Saved/`, `DerivedDataCache/`, `*.sln`, `.vs/`).

### Step 3: Verify Standalone Build & Tests in New `SkyCarrier` Repo
- Run: `Build.bat SkyCarrierEditor Win64 Development -Project=<SkyCarrier.uproject> -WaitMutex`
- Run: `Tests\run.cmd`
- Expected: **compile + tests pass with zero dependency on `TEST_Guidance`.**

### Step 4: Create `LampSeeker/SkyCarrier` on GitHub & Write Focused `README.md`
- Add `takeoff.webp`/`intercept.webp` (or `.mp4` links), HMARL formation outage metrics (`1,024 / 1,024`, `2.71 s`, `17.62 m`), controls (`F1` / `F5` / `F6` / `F7` / `Space` / `T`), and push to `main`.

### Step 5: Slim Down `TEST_Guidance` (After Step 3 & 4 Are Verified Live)
- Remove `unreal/SkyCarrier/` and `Start-SkyCarrier*.cmd` from `TEST_Guidance` (only *after* confirming `LampSeeker/SkyCarrier` builds and is pushed safely!).
- Rewrite `TEST_Guidance/README.md` strictly around **XIAO ESP32-S3 + Grove Vision AI V2 + C++20 zero-heap core + UART1 + Three.js `core.wasm`**.
- Keep `TEST_Guidance` linked to `SkyCarrier` in a single "Related Repository" line.

### Step 6: Update `LampSeeker/LampSeeker` Profile & `lampseeker.github.io`
- List **`SkyCarrier`** and **`TEST_Guidance`** as separate rows in `Featured Projects` (alongside `cad-assembly-explorer`, `WorldGraph`, `ReconDrone`), plus `Start Here` links.
- Verify public visibility of `SkyCarrier`, `TEST_Guidance`, `WorldGraph`, `ReconDrone` on GitHub.

## Non-Goals / Safety Checks
- Do **NOT** delete `unreal/SkyCarrier/` from `TEST_Guidance` until the standalone `SkyCarrier` repo passes a real `Build.bat` compile and is pushed to GitHub.
- Do **NOT** move `Unreal/SkyCarrier/Binaries`, `Intermediate`, `DerivedDataCache`, or `Saved` (ignored build outputs).
- Leave `firmware/xiao_esp32s3/main/main.cpp` and `web/sky-carrier/` untouched during the split commit.
