# XIAO ESP32-S3 Core Port Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Separate `module2_ocsort_gmc`, `module3_inekf_kalmannet`, and `module4_guidance_3d` into a heap-free, exception-free, OpenCV-free `guidance_core` static library that compiles and passes unit tests identically on PC and XIAO ESP32-S3 (ESP-IDF).

**Architecture:** Extract pure fixed-size Eigen (`float` by default for ESP32-S3 FPU, optional `double` macro for PC parity checks) core logic into `src/cpp/core/` with zero OpenCV, zero ONNX Runtime, zero `<random>`, zero `std::map`/`std::vector`/`std::unordered_set`, and zero exceptions. Keep existing desktop `module2`/`module3`/`module4` and `AutonomousGuidancePipeline` working as thin adapters (or calling the core) so `test_pipeline` and `run_6dof_sim` stay intact while `guidance_core` builds cleanly in ESP-IDF.

**Tech Stack:** C++20, Eigen3 (fixed-size matrices only), CMake 3.20+, ESP-IDF v5.5.7 (Xtensa GCC 14.4.0, `-ffp-contract=off`, `-fno-exceptions`), PC host compiler (`g++`/`clang++` or MSVC).

## Global Constraints

- **Target hardware:** XIAO ESP32-S3 (baseline from `firmware/xiao_esp32s3/MEMORY.md`: shared D/IRAM free ~287,453 B, internal 8-bit heap free ~391,560 B, single-precision FPU).
- **No OpenCV / ONNX Runtime / `<random>` / `<stdexcept>`** anywhere under `src/cpp/core/`.
- **No dynamic heap allocation** (`new`, `malloc`, `std::vector`, `std::map`, `std::unordered_set`, `std::string`, `Eigen::MatrixXd`, `Eigen::VectorXd`) anywhere under `src/cpp/core/`.
- **Fixed-size Eigen only:** `3x3`, `4x4`, `5x5`, `8x8`, `9x9`, `9x4`, `4x9` matrices parameterized by `Real` (`float` on ESP32-S3; selectable via `-DGUIDANCE_REAL_DOUBLE=1` on PC for parity tests).
- **No GMC on ESP32-S3:** `OCSORTCore` accepts an optional `const Matrix3r* affine_3x3 = nullptr` (defaults to identity).
- **No `KalmanNetGainEstimator` on ESP32-S3:** `TargetInEKFCore` implements pure InEKF only.
- **No exceptions in `guidance_core`:** replace `throw std::invalid_argument` with an `enum class GuidanceStatus : uint8_t` return code.
- **Existing desktop code preserved:** `src/cpp/test_pipeline` and `src/cpp/run_6dof_sim` must keep compiling and passing after all tasks.
- **Note on `precision.hpp`:** `firmware/xiao_esp32s3/main/precision.hpp` currently contains only the `precision::statistics<Real>` benchmark helper (no scalar typedef), so `guidance_core_types.hpp` defines `guidance::core::Real` directly and reuses the `float` vs `double` comparison pattern from `precision.hpp`.

## Review Focus

1. **Track pool exhaustion:** When active tracks reach `kMaxTracks` and a new detection arrives, `OCSORTCore::update` must drop/ignore new track creation deterministically without out-of-bounds writes or returning corrupted IDs.
2. **Observation/snapshot ring buffer wrap-around:** When a track lives longer than `kMaxObsHistory` frames, `observations` and `snapshots` overwrite the oldest entry and `get_ocm_direction(delta_t)` / `update_with_oru` safely skip missing/evicted frames instead of crashing or reading stale `P`.
3. **NaN / zero-norm / singular matrix inputs:** Zero-length bearings, `w_px <= 0`, `dist <= 1e-3`, or near-singular `s_mat` in `kalman_update_step` / `TargetInEKFCore::update` must stay finite (guarded denominator / identity fallback) without throwing or dividing by zero.
4. **Invalid guidance mode or uninitialized affine pointer:** Passing an unknown `GuidanceMode` returns `GuidanceStatus::InvalidMode` cleanly; passing `nullptr` for `affine_3x3` acts as identity without dereferencing null.
5. **`float` precision drift on ESP32-S3:** Verify `guidance_core` compiled with `float` matches `double` reference output within documented tolerances (`pos`/`vel`/`accel`), reusing the `precision.hpp` centered-offset / float-vs-double comparison pattern.

## File Structure

| Path | Responsibility |
| :--- | :--- |
| `src/cpp/core/core_types.hpp` | Defines `Real` (`float` default, `double` if `GUIDANCE_REAL_DOUBLE`), fixed-size Eigen aliases (`Vec2r`, `Vec3r`, `Vec4r`, `Vec8r`, `Vec9r`, `Mat2r`–`Mat9r`, `Mat4x8r`, `Mat8x4r`, `Mat4x9r`, `Mat9x4r`), `GuidanceStatus`, `GuidanceMode`, `Detection2DCore`, `TrackOutputCore`, and capacity constants (`kMaxTracks = 16`, `kMaxDetections = 16`, `kMaxObsHistory = 16`). |
| `src/cpp/core/guidance_3d_core.hpp` / `.cpp` | Exception-free, `Real`-typed port of `vee_map` and `GuidanceController3D` (`GuidanceController3DCore`). |
| `src/cpp/core/inekf_core.hpp` / `.cpp` | Pure `Real`-typed port of `skew`, `so3_exp_and_left_jacobian`, `exp_se23`, `log_se23`, `compensate_shutter_imu_rotation`, and `TargetInEKFCore` (no `KalmanNetGainEstimator`, no `<random>`). |
| `src/cpp/core/ocsort_core.hpp` / `.cpp` | OpenCV-free, heap-free port of Hungarian assignment (fixed `kMaxTracks x kMaxDetections`), `KalmanOCSORTTrackCore` (fixed ring buffer for observations/snapshots), `xywh_iou`, and `OCSORTCore` (accepts optional `const Mat3r* affine_3x3`). |
| `src/cpp/core/CMakeLists.txt` | Standalone `guidance_core` CMake STATIC library target (Eigen3 only, `-fno-exceptions -fno-rtti` on GCC/Clang, C++20). |
| `tests/test_guidance_core.cpp` | PC host unit tests covering all 3 core modules + all 5 Review Focus edge cases + `float` vs `double` parity check. |
| `firmware/xiao_esp32s3/main/CMakeLists.txt` & `main.cpp` | Compile `src/cpp/core/*.cpp` into the ESP-IDF firmware target and run a smoke step measuring RAM/stack usage. |

---

### Task 1: Core Types & `GuidanceController3DCore` (Module 4)

**Files:**
- Create: `src/cpp/core/core_types.hpp`
- Create: `src/cpp/core/guidance_3d_core.hpp`
- Create: `src/cpp/core/guidance_3d_core.cpp`
- Create: `src/cpp/core/CMakeLists.txt`
- Test: `tests/test_guidance_core.cpp`

**Interfaces:**
- Produces:
  - `namespace guidance::core`: `Real`, `Vec2r`..`Vec9r`, `Mat2r`..`Mat9r`, `Mat4x8r`, `Mat8x4r`, `Mat4x9r`, `Mat9x4r`
  - `enum class GuidanceStatus : uint8_t { Ok = 0, InvalidMode, PoolFull, InvalidInput }`
  - `enum class GuidanceMode : uint8_t { VectorPNG = 0, TPNG = 1 }`
  - `struct PursuitResult { Vec3r a_cmd; Vec3r omega_los; Real v_closing; }`
  - `struct AttitudeResult { Real thrust_des; Vec3r omega_des; Mat3r r_des; }`
  - `GuidanceController3DCore::compute_pursuit_accel(..., GuidanceMode mode, PursuitResult& out) const noexcept -> GuidanceStatus`
  - `GuidanceController3DCore::clip_accel`, `compute_range_free_los_rate`, `compute_range_free_pursuit_accel`, `compute_collision_avoidance_accel`, `accel_to_attitude_rates`

- [ ] **Step 1: Write failing unit tests for `GuidanceController3DCore`**
  Add tests in `tests/test_guidance_core.cpp`:
  - `test_guidance_vector_png_and_tpng_match_finite`: known `p_self`, `v_self`, `p_tgt`, `v_tgt` return `GuidanceStatus::Ok`, `a_cmd.norm() <= a_max_`.
  - `test_guidance_invalid_mode_returns_error`: casting `static_cast<GuidanceMode>(99)` returns `GuidanceStatus::InvalidMode` without throwing.
  - `test_guidance_zero_distance_and_hover_attitude`: `p_tgt == p_self` and `a_cmd == Zero` stay finite (`std::isfinite`).
- [ ] **Step 2: Run test to verify it fails**
  Configure/build `tests/test_guidance_core.cpp` against `src/cpp/core` and verify compile failure (missing headers).
- [ ] **Step 3: Implement `core_types.hpp`, `guidance_3d_core.hpp/.cpp`, and `src/cpp/core/CMakeLists.txt`**
  Use fixed-size Eigen types over `Real` (`float` default, `double` when `GUIDANCE_REAL_DOUBLE=1`). Port `src/cpp/module4_guidance_3d.cpp` verbatim without `<stdexcept>` or `<string>`. Add `-fno-exceptions -fno-rtti` compile options for GCC/Clang in `src/cpp/core/CMakeLists.txt`.
- [ ] **Step 4: Build and run `test_guidance_core`**
  Expected: `PASS` with `-fno-exceptions -fno-rtti` enabled.
- [ ] **Step 5: Commit**
  `git add src/cpp/core/core_types.hpp src/cpp/core/guidance_3d_core.hpp src/cpp/core/guidance_3d_core.cpp src/cpp/core/CMakeLists.txt tests/test_guidance_core.cpp`

---

### Task 2: `TargetInEKFCore` (Module 3, Pure InEKF)

**Files:**
- Create: `src/cpp/core/inekf_core.hpp`
- Create: `src/cpp/core/inekf_core.cpp`
- Modify: `src/cpp/core/CMakeLists.txt`
- Test: `tests/test_guidance_core.cpp`

**Interfaces:**
- Consumes: `core_types.hpp` (`Real`, `Vec2r`, `Vec3r`, `Vec4r`, `Vec9r`, `Mat3r`, `Mat4r`, `Mat5r`, `Mat9r`, `Mat4x9r`, `Mat9x4r`)
- Produces:
  - `skew`, `so3_exp_and_left_jacobian`, `exp_se23`, `log_se23`, `compensate_shutter_imu_rotation`
  - `class TargetInEKFCore` with `reset()`, `predict(Real dt)`, `pixel_to_world_bearing_and_depth(...)`, `update(const Vec2r& uv, Real w_px, const Vec3r& self_pos, const Mat3r& self_rot_world, Real dt, Real latency_sec, const Vec3r* omega_self, Real shutter_dt, const Vec3r* target_accel_est, Vec3r& out_future_pos, Vec3r& out_vel) noexcept`

- [ ] **Step 1: Write failing unit tests for `TargetInEKFCore`**
  - `test_se23_exp_log_roundtrip`: `log_se23(exp_se23(xi))` matches `xi` within `1e-4f` (or `1e-9` for `double`).
  - `test_inekf_constant_velocity_convergence`: 50 synthetic observations of a moving target converge position error `< 1.0` m and velocity error `< 1.0` m/s.
  - `test_inekf_small_angle_and_zero_width`: `w_px == 0`, `phi == Zero`, `shutter_dt == 0` return finite values.
- [ ] **Step 2: Run test to verify it fails**
  Expected: FAIL (missing `inekf_core.hpp`).
- [ ] **Step 3: Implement `inekf_core.hpp/.cpp` and register in `src/cpp/core/CMakeLists.txt`**
  Port `TargetInEKF` and SE2(3) helpers from `src/cpp/module3_inekf_kalmannet.cpp` without `KalmanNetGainEstimator`, `<random>`, or `std::optional` (use nullable `const Vec3r*` pointers to match embedded conventions). Guard `s_mat` solve/inverse with `ldlt()` or finite check before applying `xi`.
- [ ] **Step 4: Build and run `test_guidance_core`**
  Expected: `PASS`.
- [ ] **Step 5: Commit**
  `git add src/cpp/core/inekf_core.hpp src/cpp/core/inekf_core.cpp src/cpp/core/CMakeLists.txt tests/test_guidance_core.cpp`

---

### Task 3: `OCSORTCore` (Module 2, OpenCV-Free & Static Pool)

**Files:**
- Create: `src/cpp/core/ocsort_core.hpp`
- Create: `src/cpp/core/ocsort_core.cpp`
- Modify: `src/cpp/core/CMakeLists.txt`
- Test: `tests/test_guidance_core.cpp`

**Interfaces:**
- Consumes: `core_types.hpp` (`kMaxTracks`, `kMaxDetections`, `kMaxObsHistory`, `Detection2DCore`, `TrackOutputCore`, `Mat3r`, `Mat4r`, `Mat8r`, `Vec2r`, `Vec4r`, `Vec8r`)
- Produces:
  - `struct ObsRingEntry { int frame_idx; Vec4r z; bool valid; };`
  - `struct SnapshotRingEntry { int frame_idx; Vec8r x; Mat8r P; bool valid; };`
  - `hungarian_assign(const Real* cost, int rows, int cols, int* out_row, int* out_col, int& out_count) noexcept` (uses fixed stack arrays sized to `kMaxTracks`/`kMaxDetections`)
  - `class KalmanOCSORTTrackCore` (fixed `std::array<ObsRingEntry, kMaxObsHistory>` and `std::array<SnapshotRingEntry, kMaxObsHistory>`)
  - `class OCSORTCore` with `reset() noexcept` and `size_t update(std::span<const Detection2DCore> detections, std::span<TrackOutputCore> out_tracks, const Mat3r* affine_3x3 = nullptr) noexcept`

- [ ] **Step 1: Write failing unit tests for `OCSORTCore`**
  - `test_ocsort_tracks_single_and_multiple_targets`: stable IDs across 20 frames with `affine_3x3 == nullptr`.
  - `test_ocsort_applies_external_affine`: passing a translation `Mat3r` shifts predicted box by `(tx, ty)`.
  - `test_ocsort_pool_exhaustion`: feeding `kMaxTracks + 5` detections outputs at most `kMaxTracks` tracks with zero UB/overflow.
  - `test_ocsort_ring_buffer_wraparound_and_oru`: running `kMaxObsHistory + 10` frames with a 3-frame occlusion gap handles evicted snapshots cleanly and keeps finite state.
- [ ] **Step 2: Run test to verify it fails**
  Expected: FAIL (missing `ocsort_core.hpp`).
- [ ] **Step 3: Implement `ocsort_core.hpp/.cpp` and register in `src/cpp/core/CMakeLists.txt`**
  Use `std::array` pools instead of `std::vector`, `std::map`, and `std::unordered_set`. Replace `Eigen::MatrixXd` in Hungarian assignment and cost matrix with fixed 2D stack arrays (`kMaxTracks x kMaxDetections`). Note the SRAM budget: `16 tracks * 16 snapshots * (8 + 64) * 4 B = ~73.7 KB` in `float` (versus ~147 KB in `double`) — consider `kMaxObsHistory = 8` if total static footprint needs to stay under ~40 KB, and add `static_assert` printing/bounding `sizeof(OCSORTCore)`.
- [ ] **Step 4: Build and run `test_guidance_core`**
  Expected: `PASS`.
- [ ] **Step 5: Commit**
  `git add src/cpp/core/ocsort_core.hpp src/cpp/core/ocsort_core.cpp src/cpp/core/CMakeLists.txt tests/test_guidance_core.cpp`

---

### Task 4: Desktop Parity & ESP32-S3 Firmware Smoke Integration

**Files:**
- Modify: `src/cpp/CMakeLists.txt` (add `add_subdirectory(core)` or link option without breaking existing `test_pipeline` / `run_6dof_sim`)
- Modify: `tests/test_guidance_core.cpp` (add `float` vs `double` tolerance comparison test)
- Modify: `firmware/xiao_esp32s3/main/CMakeLists.txt`
- Modify: `firmware/xiao_esp32s3/main/main.cpp`

**Interfaces:**
- Consumes: `guidance_core` target (`core_types.hpp`, `guidance_3d_core.hpp`, `inekf_core.hpp`, `ocsort_core.hpp`)
- Produces: Verified ESP-IDF binary size and QEMU heap/stack report for `OCSORTCore + TargetInEKFCore + GuidanceController3DCore` running one synthetic cycle.

- [ ] **Step 1: Add `float` vs `double` parity check in `tests/test_guidance_core.cpp`**
  Run the same 30-frame synthetic trajectory compiled under both default `float` and `-DGUIDANCE_REAL_DOUBLE=1` and assert position/accel difference stays within tolerance (`< 0.1` m, `< 0.2` m/s²).
- [ ] **Step 2: Run PC tests for both `float` and `double` builds + existing `test_pipeline`**
  Expected: all `PASS`.
- [ ] **Step 3: Wire `src/cpp/core/*.cpp` into `firmware/xiao_esp32s3/main/CMakeLists.txt` (with Eigen include path) and add a minimal `guidance_core` smoke call in `main.cpp`**
  Keep `OCSORTCore` static (BSS, not task stack) and log `sizeof(OCSORTCore)`, `sizeof(TargetInEKFCore)`, free internal 8-bit heap, and minimum task stack watermark.
- [ ] **Step 4: Build with `Build-XIAO.cmd` (or WSL ESP-IDF) and verify size/QEMU log**
  Confirm:
  - Compiles with zero OpenCV/ONNX/exception dependencies.
  - Shared D/IRAM and free internal 8-bit heap remain safely within ESP32-S3 limits.
- [ ] **Step 5: Commit**
  `git add src/cpp/CMakeLists.txt tests/test_guidance_core.cpp firmware/xiao_esp32s3/main/CMakeLists.txt firmware/xiao_esp32s3/main/main.cpp`
