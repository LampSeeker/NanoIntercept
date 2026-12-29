# AeroKit Phase 2 Python Bindings (`import aerokit`) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Expose the zero-heap C++20 AeroKit core (`OCSORT`, `InEKF`, `OGLSingerFOV`, `UartParser`) as an installable Python module (`import aerokit`) behind `-DAEROKIT_BUILD_PYTHON=ON`, and verify numerical parity against both `guidance_pipeline/` and the C++ `test_guidance_core` / 481-frame `sensor-bench.json` fixtures.

**Architecture:** Keep `src/cpp/core/` and `include/aerokit/` 100% untouched (`0 B` heap, `-fno-exceptions -fno-rtti` on GCC/Clang, `/GR- /EHs-c-` on MSVC). Add an opt-in `-DAEROKIT_BUILD_PYTHON=ON` block in root `CMakeLists.txt` (enabling `CMAKE_POSITION_INDEPENDENT_CODE` only when `ON`) that builds a single `nanobind` C++20 extension module (`aerokit._aerokit` from `src/python/bindings.cpp`) linked against `AeroKit::Core`, `AeroKit::Tracking`, `AeroKit::Estimation`, `AeroKit::Guidance`, and `AeroKit::Comm`, packaged with `scikit-build-core` (`pyproject.toml` + `python/aerokit/__init__.py`). Bind only public headers under `include/aerokit/{core,tracking,estimation,guidance,comm}/` (no `include/aerokit/detail/`) so Phase 3 `detail/` encapsulation requires zero binding rewrites.

**Tech Stack:** C++20 (`Eigen3` fixed-size matrices), CMake 3.20+, `nanobind` (`nanobind/eigen/dense.h`), `scikit-build-core`, Python 3.12/3.13 (`numpy`, `unittest` / `pytest`).

**Spec:** AeroKit SDK Handoff — Phase 2 (`-DAEROKIT_BUILD_PYTHON=ON`, `import aerokit`, `tests/test_python_bindings.py`).

## Global Constraints

- Zero modifications to `src/cpp/core/*` and `include/aerokit/*`; C++ core object files must retain `-fno-exceptions -fno-rtti` (`/GR- /EHs-c-` on MSVC) and `0` dynamic allocation symbols.
- `AEROKIT_BUILD_PYTHON` must default to `OFF` so `DESKTOP`, `EMBEDDED` (ESP32-S3), and `WASM` C++ builds require neither Python nor `nanobind`.
- `src/python/bindings.cpp` must include only public headers (`<aerokit/core/types.hpp>`, `<aerokit/tracking/ocsort.hpp>`, `<aerokit/estimation/inekf.hpp>`, `<aerokit/guidance/ogl_singer_fov.hpp>`, `<aerokit/comm/uart_parser.hpp>`, `<aerokit/comm/uart_protocol.hpp>`), never `aerokit/detail/*`.
- All per-call buffers inside `bindings.cpp` for detections, tracks, and UART packets must use fixed-size stack `std::array` (`kMaxDetections = 16`, `kMaxTracks = 16`, `kVisionMaxPacketBytes = 365`) and guard C++ core invocations with `Eigen::internal::set_is_malloc_allowed(false)` whenever `EIGEN_RUNTIME_NO_MALLOC` is defined.
- Cross-language tolerances (`float32` C++ core vs `float64` Python reference / C++ fixtures): `1e-4` to `1e-5` on single-step vectors, `<= 2e-4` across multi-frame trajectories and 481-frame `sensor-bench.json` (which prints 5 decimal places, `1e-5` rounding).

## File Structure

- Modify: `CMakeLists.txt` — add `option(AEROKIT_BUILD_PYTHON "Build AeroKit Python bindings" OFF)`, conditional `CMAKE_POSITION_INDEPENDENT_CODE ON`, Windows `vcpkg` prefix hint if `Eigen3_DIR` is unset, and `nanobind_add_module(_aerokit ...)` + output/install rules.
- Create: `pyproject.toml` — minimal `scikit-build-core` + `nanobind` configuration setting `AEROKIT_BUILD_PYTHON=ON` and `AEROKIT_BUILD_TESTS=OFF` for `pip install --no-build-isolation -e .`.
- Create: `python/aerokit/__init__.py` — public Python package exporting `Core`, `Tracking`, `Estimation`, `Guidance`, and `Comm` symbols from `._aerokit`.
- Create: `src/python/bindings.cpp` — `nanobind` bindings for `Detection2DCore`, `TrackOutputCore`, `GuidanceStatus`, `GuidanceMode`, `OCSORTCore`, `TargetInEKFCore`, `OglSingerFovParams`, `PursuitResult`, `AttitudeResult`, `PropagatedTargetState`, `propagate_target_state`, `GuidanceController3DCore`, `DetectionWire`, `ParsedDetectionFrame`, `VisionUartParser`, `crc16_ccitt`, and `encode_detection_packet`.
- Create: `tests/test_python_bindings.py` — `unittest.TestCase` test suite (compatible with both `unittest` and `pytest`) verifying every bound module, edge cases, Python `guidance_pipeline/` parity, C++ fixtures (`PARITY`, `OGL_XVAL1..3`), and 481-frame `sensor-bench.json` end-to-end replay parity.

## Review Focus

1. Empty or oversized detection inputs (`0` rows, 1D `(4,)`/`(6,)` array, or `> 16` rows in `OCSORTCore.update` / `update_array`): `0` rows must return empty list / `(0, 7)` array; `> 16` rows must safely clamp to `kMaxDetections` (`16`) without buffer overrun; invalid column count (`< 4`) must raise `ValueError`.
2. Oversized UART detection count (`> 16` detections passed to `encode_detection_packet`, or corrupted wire header byte `num_detections > 16` fed to `VisionUartParser`): `encode_detection_packet` must raise `ValueError`; `VisionUartParser` must increment `length_errors()` and recover on the next valid packet.
3. Optional pointer arguments (`None` vs 3-vector / 3x3 matrix for `affine_3x3`, `cam_to_body_rot`, `omega_self`, `target_accel_est`, `target_accel`, `self_accel`, `self_boresight`, `det_accel`): passing `None` must map cleanly to `nullptr`, while wrong-shaped arrays must raise a Python `TypeError`/`ValueError` instead of reading out-of-bounds memory.
4. Invalid guidance mode (e.g. out-of-range integer / invalid mode in `GuidanceController3DCore.compute_pursuit_accel` or `try_compute_pursuit_accel`) and `180°` collinear boresight (`u_r == -u_cam`) in `OglSingerFov`: invalid mode must report `GuidanceStatus.InvalidMode` / raise `ValueError`, and collinear boresight must return finite acceleration without `NaN`.
5. Co-existence of `-DAEROKIT_BUILD_TESTS=ON -DAEROKIT_BUILD_PYTHON=ON`: `EIGEN_RUNTIME_NO_MALLOC` active in both C++ tests and `_aerokit` must pass all 4 C++ CTest executables and all Python tests with `0` dynamic Eigen allocations.

---

### Task 1: Failing Python Binding Verification Suite (`tests/test_python_bindings.py`)

**Files:**
- Create: `tests/test_python_bindings.py`

**Interfaces:**
- Consumes (target `aerokit` Python API):
  - Constants: `MAX_TRACKS == 16`, `MAX_DETECTIONS == 16`, `VISION_MAX_PACKET_BYTES == 365`, `REAL_DTYPE in ("float32", "float64")`
  - Enums: `GuidanceStatus.{Ok, InvalidMode, PoolFull, InvalidInput}`, `GuidanceMode.{VectorPNG, TPNG, OglSingerFov, OglSingerFovRL}`
  - Core structs: `Detection2DCore(cx=0, cy=0, w=0, h=0, score=1, class_id=0)` (alias `Detection2D`), `TrackOutputCore` (alias `TrackOutput`)
  - Tracking: `OCSORTCore(iou_threshold=0.2, lambda_ocm=0.2, max_age=30, min_hits=1)` (alias `OCSORT`) with `.reset()`, `.active_track_count()`, `.update(dets, affine_3x3=None) -> list[TrackOutputCore]`, `.update_array(dets_ndarray, affine_3x3=None) -> np.ndarray` `(K, 7)`
  - Estimation: `TargetInEKFCore(fx=600, fy=600, cx=320, cy=240, target_real_width=0.45, cam_to_body_rot=None)` (alias `InEKF`) with `.reset()`, `.predict(dt)`, `.pixel_to_world_bearing_and_depth(uv, w_px, self_rot_world, omega_self=None, shutter_dt=0.0) -> (bearing, depth)`, `.update(uv, w_px, self_pos_world, self_rot_world, dt=0.02, latency_sec=0.035, omega_self=None, shutter_dt=0.0, target_accel_est=None) -> (future_pos, vel)`
  - Guidance: `OglSingerFovParams`, `PursuitResult`, `AttitudeResult`, `PropagatedTargetState`, `propagate_target_state(det_pos, det_vel, det_accel=None, latency_sec=0.0, max_latency_sec=0.20)`, `GuidanceController3DCore(nav_constant=4.0, max_accel=15.0, mass_kg=1.2, attitude_kp=6.0, min_effective_range=3.0, min_vertical_accel=-6.0)` (alias `OGLSingerFOV`) with `.set_ogl_params(p)`, `.ogl_params()`, `.clip_accel(a)`, `.apply_fov_barrier(a_base, u_r, u_cam)`, `.compute_pursuit_accel(...) -> PursuitResult`, `.try_compute_pursuit_accel(...) -> (GuidanceStatus, PursuitResult)`, `.compute_range_free_los_rate(...)`, `.compute_range_free_pursuit_accel(...)`, `.compute_collision_avoidance_accel(...)`, `.accel_to_attitude_rates(...)`
  - Comm: `DetectionWire(x=0, y=0, w=0, h=0, score=0, class_id=0)`, `ParsedDetectionFrame`, `VisionUartParser` (alias `UartParser`) with `.reset()`, `.feed_byte(b) -> Optional[ParsedDetectionFrame]`, `.feed_bytes(buf) -> list[ParsedDetectionFrame]`, `.crc_errors()`, `.length_errors()`, `crc16_ccitt(data, init=0xFFFF) -> int`, `encode_detection_packet(frame_id, timestamp_ms, dets) -> bytes`

- [x] **Step 1: Write `tests/test_python_bindings.py` covering all 4 modules, review-focus edge cases, `guidance_pipeline/` parity, C++ `PARITY`/`OGL_XVAL1..3` fixtures, and 481-frame `sensor-bench.json` end-to-end parity**
- [x] **Step 2: Run test suite to verify RED failure before building bindings**
  Run: `.\.venv\Scripts\python.exe -m unittest tests.test_python_bindings -v`
  Expected: FAIL / ERROR with `ModuleNotFoundError: No module named 'aerokit'`

---

### Task 2: CMake `-DAEROKIT_BUILD_PYTHON=ON`, `nanobind` Module & Editable Packaging

**Files:**
- Modify: `CMakeLists.txt`
- Create: `pyproject.toml`
- Create: `python/aerokit/__init__.py`
- Create: `src/python/bindings.cpp`

**Interfaces:**
- Consumes: Public headers under `include/aerokit/{core,tracking,estimation,guidance,comm}/` and CMake targets `AeroKit::{Core,Tracking,Estimation,Guidance,Comm}`.
- Produces: Installable & importable `aerokit` package (`aerokit._aerokit`) matching all signatures asserted in Task 1.

- [x] **Step 1: Install `eigen3:x64-windows` in local Windows `vcpkg` and `nanobind`, `scikit-build-core`, `pytest` in `.venv` so offline `--no-build-isolation` builds work reproducibly**
  Run: `C:\Users\cupdd\vcpkg\vcpkg.exe install eigen3:x64-windows` and `.\.venv\Scripts\python.exe -m pip install nanobind scikit-build-core pytest`
  Expected: `eigen3:x64-windows` and `.venv` packages installed with exit code 0.
- [x] **Step 2: Implement `CMakeLists.txt` (`AEROKIT_BUILD_PYTHON`), `pyproject.toml`, `python/aerokit/__init__.py`, and `src/python/bindings.cpp`**
- [x] **Step 3: Build & install editable `aerokit` package into `.venv` (`--no-build-isolation`) and build standalone CMake (`-DAEROKIT_BUILD_TESTS=ON -DAEROKIT_BUILD_PYTHON=ON`)**
  Run: `.\.venv\Scripts\python.exe -m pip install --no-build-isolation -e .`
  Expected: Successfully installed `aerokit` in `.venv`.
- [x] **Step 4: Run `tests/test_python_bindings.py` via both `pytest` and `unittest` to verify GREEN**
  Run: `.\.venv\Scripts\python.exe -m pytest tests/test_python_bindings.py -v`
  Expected: 100% PASS.

---

### Task 3: Cross-Platform C++ Regression, Zero-Heap Audit & Full Suite Verification

**Files:**
- Test only (verify `git diff -- src/cpp/core include/aerokit` is empty)

- [x] **Step 1: Build and run all C++ unit tests (`ctest`) with `-DAEROKIT_BUILD_TESTS=ON -DAEROKIT_BUILD_PYTHON=ON` on Windows MSVC**
  Run: `cmake -S . -B build/py-win -DAEROKIT_BUILD_TESTS=ON -DAEROKIT_BUILD_PYTHON=ON -DPython_EXECUTABLE="$PWD/.venv/Scripts/python.exe"` then `cmake --build build/py-win --config Release` then `ctest --test-dir build/py-win -C Release --output-on-failure`
  Expected: `4/4` C++ tests pass (`test_aerokit`, `test_guidance_core`, `test_vision_tx_bridge`, `test_vision_uart_parser`) AND `PYTHONPATH=build/py-win/python .\.venv\Scripts\python.exe -m pytest tests/test_python_bindings.py -v` passes with `EIGEN_RUNTIME_NO_MALLOC` active!
- [x] **Step 2: Build and run C++ core tests (`EMBEDDED` & `DESKTOP` profiles, `float` & `double`) and symbol-table zero-heap audit (`nm -u`) on WSL GCC**
  Run: `cmake` + `ctest` + `nm -u` check on `libaerokit_*.a` in WSL temporary build dir.
  Expected: `4/4` tests pass in `float` and `double`, `0` dynamic allocation symbols (`_Znwm`, `_Znam`, `malloc`, `calloc`, `realloc`, `free`) in `libaerokit_*.a`, and `git diff -- src/cpp/core include/aerokit` is completely empty.
- [x] **Step 3: Run full Python regression suite (`unittest discover` + `pytest`) and commit clean Phase 2 changes**
  Run: `.\.venv\Scripts\python.exe -m unittest discover -s tests -v`
  Expected: All existing 27 tests + all new `test_python_bindings.py` tests pass with 0 failures.
