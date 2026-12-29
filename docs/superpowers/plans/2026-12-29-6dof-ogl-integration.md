# 6-DoF Attitude Dynamics ↔ OGL_SINGER_FOV Integration Plan

**Goal:** Connect a lightweight interceptor 6-DoF attitude/thrust adapter (`stepInterceptor6DoF`) to `OGL_SINGER_FOV` via `physicsMode: '3dof' | '6dof'` (default `'3dof'`), sharing `camQuaternion` / `u_cam` as a single source of truth across guidance, FOV checking, and 3D rendering without touching any unstaged `src/flight/*` files.

## Confirmed Parameters
- Default camera upward mount tilt: `25°` (UI slider `0° ~ 45°`).
- Attitude response time constant: `tau_att = 0.04 s`, max body rate: `500°/s`.
- Body frame (Three.js): thrust along `+Y`, forward along `-Z`, right along `+X`.
- Gravity: `g = (0, -9.81, 0)`.

## Single Source of Truth (`camQuaternion`, `u_cam`, `a_m_actual`)
1. `computeOglSingerFovAccel(..., { selfAccel: a_m_actual, selfBoresight: u_cam })`
2. `sim.js` FOV check: `offBoresightDeg = u_cam.angleTo(toTarget)` in `6dof` mode
3. `scene.js`: `observer.unit.quaternion.copy(sample.obsQuaternion)` and `fov.group.quaternion.copy(sample.camQuaternion)`
- Handover order preserved: `oglRes.aCmd` → `0.20 s` blend with `obsAccCue` → project perpendicular to `obsAxis` → `applyFovBarrier(..., uCam)` → final clip.

## Files Modified
- `web/sky-carrier/src/replay/sim.js` — export `stepInterceptor6DoF`; add `physicsMode` (`'3dof'` default) and `camTiltDeg` (`25` default); emit `obsQuaternion`, `camQuaternion`, `boresightVec`.
- `web/sky-carrier/src/replay/scene.js` — apply `sample.obsQuaternion` and `sample.camQuaternion` when present.
- `web/sky-carrier/replay.html` & `src/replay/app.js` — add `3-DoF | 6-DoF` toggle and `카메라 틸트` slider (`0°..45°`, default `25°`).
- `web/sky-carrier/tests/sim.test.js` — add 6-DoF unit tests verifying `u_cam != u_m` decoupling, `a_m_actual` finiteness & `<= 14 G` bound, and `camQuaternion` / `obsQuaternion` propagation.
