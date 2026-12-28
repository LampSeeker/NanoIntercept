# OGL_SINGER_FOV Guidance Mode Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add the 4th guidance mode (`OGL_SINGER_FOV`: 2nd-order vision-delay state propagation + Zarchan 1st-order autopilot-lag OGL + Singer switchback decay + closed-form 1-constraint KKT FOV barrier) to the zero-heap C++20 core and the Three.js replay sandbox with 1:1 math parity, TDD verification, 15-seed benchmarking, and ESP32-S3 metrics.

**Architecture:** Extract pure, heap-free value functions (`propagate_target_state`, `compute_ogl_singer_fov_accel` inside `GuidanceController3DCore` for C++; `propagateTargetState`, `computeOglSingerFovAccel` in `sim.js` for JS) with identical constants, branch order, and numerical guards. Keep all existing 7-argument `compute_pursuit_accel` call sites untouched. In `sim.js`, apply the KKT FOV barrier **after** the `0.20 s` mid-course handover blend and immediately **before** final `clip_accel`.

**Tech Stack:** C++20 (`-fno-exceptions -fno-rtti`, `float` default, Eigen fixed-size matrices, zero heap), ES modules + Three.js (`node --test`), ESP32-S3 (`firmware/xiao_esp32s3` check / host timing + FLOPs estimate).

**Spec:** Notion — [OGL_SINGER_FOV 유도 법칙 개선 설계](https://app.notion.com/p/4445b029aea6815183d2dc7250e12d19)

## Global Constraints

- Zero heap in C++ core (`core_types.hpp`, `guidance_3d_core.hpp/.cpp`): no `new`, `malloc`, `std::vector`, exceptions, or RTTI.
- Preserve 100% compatibility for existing 7-argument `compute_pursuit_accel(...)` callers (`main.cpp`, `test_guidance_core.cpp`, `flight_replay.cpp`).
- Handover pipeline order in `sim.js`: `propagateTargetState` → `computeOglSingerFovAccel` (base term without FOV barrier when blending) → `0.20 s` `smoothstep` handover blend with `obsAccCue` → project perpendicular to `obsAxis` → apply closed-form KKT FOV barrier → final `clip_accel`.
- Three required numerical guards:
  1. `d_hat_pull` normalization guard: skip barrier term if `norm_sq < 1e-8` (prevents zero-vector / NaN propagation when `u_r` is collinear with `u_cam`).
  2. Pointer fallbacks: `self_boresight == nullptr` uses `u_m`, and if `||v_m|| < 1e-3` falls back to `u_r`; `self_accel == nullptr` treats `a_{m,perp} = 0`.
  3. C++ (`float32`) ↔ JS cross-validation tolerance: `1e-4` per component.
- Minimal UI in `replay.html` / `app.js`: 4-way selector (`순수추격 | PNG | APN | OGL-FOV`) and 1 slider (`표적 기동 시정수 (τ_m)`, `0.10..1.50 s`, default `0.32 s`).

## File Structure

- Modify: `src/cpp/core/core_types.hpp` — add `GuidanceMode::OglSingerFov = 2`.
- Modify: `src/cpp/core/guidance_3d_core.hpp` — add `PropagatedTargetState`, `OglSingerFovParams`, `propagate_target_state(...)`, `set_ogl_params(...)`, `ogl_params()`, and optional `self_accel`/`self_boresight` args on `compute_pursuit_accel(...)` (plus helper `apply_fov_barrier(...)`).
- Modify: `src/cpp/core/guidance_3d_core.cpp` — implement `propagate_target_state`, `apply_fov_barrier`, and `GuidanceMode::OglSingerFov` branch.
- Modify: `tests/test_guidance_core.cpp` — add TDD unit tests covering propagation, OGL clamping at `t_go -> 0`, Singer decay limits, FOV deadzone & KKT activation, `d_hat_pull` collinearity guard (`norm_sq < 1e-8`), `nullptr` / zero-velocity fallbacks, deterministic cross-validation vector printout, and micro-benchmark timing (`µs`/step).
- Modify: `web/sky-carrier/src/replay/sim.js` — export `DEFAULT_OGL_PARAMS`, `propagateTargetState`, `applyFovBarrier`, `computeOglSingerFovAccel`; wire `guidanceLaw === 'ogl_singer_fov'` into `generateEngagement` with handover-then-barrier ordering.
- Modify: `web/sky-carrier/tests/sim.test.js` — add unit tests for JS pure functions, numerical guards, C++ (`float32`) ↔ JS parity (`tol = 1e-4`), and 4-mode `seed 101..115` coverage.
- Modify: `web/sky-carrier/replay.html` & `web/sky-carrier/src/replay/app.js` — add 4th button `OGL-FOV` (`data-law="ogl_singer_fov"`) and `singer-tau` slider (`0.10..1.50 s`, default `0.32 s`).

## Review Focus

1. Collinear `u_r` and `u_cam` (e.g. target directly behind camera at `180°` or directly ahead at `0°`): `u_r - dot(u_r, u_cam) * u_cam` has `norm_sq == 0`; must return finite command with no NaN.
2. Zero/low interceptor velocity (`||v_m|| < 1e-3`) with `self_boresight == nullptr`: must fall back cleanly to `u_r`.
3. `t_go -> 0` and `dist -> 0`: `x_eval` must clamp cleanly at `max(t_go_min / tau, 1.5)` and blend smoothly to PNG without `float32` denominator cancellation.
4. `self_accel == nullptr`: `a_{m,perp}` must contribute exactly zero.
5. Handover phase (`0 < t - lockStartTime < 0.20 s`) when target is near the FOV edge: FOV barrier must act on the **blended** command before final clipping, not get diluted away by `lerp(..., obsAccCue)`.

---

### Task 1: C++ Core `OGL_SINGER_FOV` & Unit Tests (TDD)

**Files:**
- Modify: `src/cpp/core/core_types.hpp`
- Modify: `src/cpp/core/guidance_3d_core.hpp`
- Modify: `src/cpp/core/guidance_3d_core.cpp`
- Test: `tests/test_guidance_core.cpp`

**Interfaces:**
- Produces:
  - `GuidanceMode::OglSingerFov = 2`
  - `struct PropagatedTargetState { Vec3r pos; Vec3r vel; Vec3r accel; };`
  - `struct OglSingerFovParams { Real autopilot_tau = 0.055; Real t_go_min = 0.12; Real max_gain_mult = 1.85; Real singer_tau_m = 0.32; Real fov_half_angle_rad = 1.3962634; Real fov_deadzone_ratio = 0.80; Real fov_barrier_gain = 0.75; Real closing_floor_ratio = 0.50; };`
  - `propagate_target_state(det_pos, det_vel, det_accel, latency_sec, max_latency_sec = 0.20) noexcept -> PropagatedTargetState`
  - `GuidanceController3DCore::set_ogl_params(const OglSingerFovParams&) noexcept`
  - `GuidanceController3DCore::apply_fov_barrier(const Vec3r& a_base, const Vec3r& u_r, const Vec3r& u_cam) const noexcept -> Vec3r`
  - `GuidanceController3DCore::compute_pursuit_accel(..., GuidanceMode mode, PursuitResult& out, const Vec3r* self_accel = nullptr, const Vec3r* self_boresight = nullptr) const noexcept -> GuidanceStatus`

- [ ] **Step 1:** Add failing tests in `tests/test_guidance_core.cpp` for propagation, OGL `t_go -> 0` stability, Singer decay endpoints, FOV 80% deadzone vs edge activation, collinear `180°` `norm_sq < 1e-8` guard, `nullptr` / zero-velocity fallbacks, and deterministic parity printout + timing benchmark.
- [ ] **Step 2:** Compile & run `test_guidance_core` to confirm failure.
- [ ] **Step 3:** Implement the structs, helper functions, and `GuidanceMode::OglSingerFov` branch in `core_types.hpp`, `guidance_3d_core.hpp`, `guidance_3d_core.cpp`.
- [ ] **Step 4:** Compile & run `test_guidance_core` (both `float` and `double` builds if available) and confirm PASS + `0 B` heap.

### Task 2: JS Pure Functions, Handover Integration & Minimal UI

**Files:**
- Modify: `web/sky-carrier/src/replay/sim.js`
- Modify: `web/sky-carrier/replay.html`
- Modify: `web/sky-carrier/src/replay/app.js`
- Test: `web/sky-carrier/tests/sim.test.js`

**Interfaces:**
- Consumes: Task 1 exact math, constants, and parity vector printed by `test_guidance_core` (`float`).
- Produces:
  - `export const DEFAULT_OGL_PARAMS`
  - `export function propagateTargetState(detPos, detVel, detAccel, latencySec, maxLatencySec = 0.20)`
  - `export function applyFovBarrier(aBase, uR, uCam, aMax, params = DEFAULT_OGL_PARAMS)`
  - `export function computeOglSingerFovAccel(input, params = DEFAULT_OGL_PARAMS)`

- [ ] **Step 1:** Add failing tests in `web/sky-carrier/tests/sim.test.js` for `propagateTargetState`, `computeOglSingerFovAccel`, collinear `180°` guard, `null` / zero-velocity fallbacks, handover barrier behavior, and C++ (`float32`) ↔ JS parity (`tol = 1e-4`).
- [ ] **Step 2:** Run `node --test tests/sim.test.js` and confirm failure.
- [ ] **Step 3:** Implement exports and `ogl_singer_fov` branch (with handover-then-barrier-then-clip ordering) in `sim.js`.
- [ ] **Step 4:** Update `replay.html` and `app.js` with `OGL-FOV` button and `표적 기동 시정수 (τ_m)` slider.
- [ ] **Step 5:** Run `node --test tests/sim.test.js tests/vision.test.js` and confirm all PASS.

### Task 3: 15-Seed Benchmark & ESP32-S3 Verification Report

- [ ] **Step 1:** Run a Node benchmark script across `seed 101..115` for `pp`, `png`, `apn`, and `ogl_singer_fov`, recording hit rate, mean miss distance, `OUT_OF_FOV` count, peak command G, and full per-seed breakdown highlighting `seed 115`.
- [ ] **Step 2:** Verify `npm run build:portfolio` succeeds cleanly.
- [ ] **Step 3:** Measure C++ `compute_pursuit_accel(OglSingerFov)` execution time (`µs`/step), estimated FLOPs, `sizeof` static footprint, and `0 B` dynamic allocation.
- [ ] **Step 4:** Present concise Korean verification report with tables and Ponytail caveats.
