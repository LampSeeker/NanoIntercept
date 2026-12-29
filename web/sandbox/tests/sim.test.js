import test from 'node:test';
import assert from 'node:assert/strict';
import { Vector3 } from 'three';
import {
  DEFAULT_OGL_PARAMS,
  applyFovBarrier,
  computeOglSingerFovAccel,
  generateEngagement,
  propagateTargetState,
  stepInterceptor6DoF,
} from '../src/replay/sim.js';

test('closed-loop 3D first-pass engagement completes within realistic flight envelope', () => {
  let hits = 0;
  for (let seed = 101; seed <= 115; seed++) {
    const run = generateEngagement(seed, { fps: 30, latency: 33 });
    assert.ok(run.tgtAlt >= 30 && run.tgtAlt <= 120, `alt ${run.tgtAlt}`);
    assert.ok(run.tgtSpeed >= 28 && run.tgtSpeed <= 38, `tgtSpeed ${run.tgtSpeed}`);
    assert.ok(run.obsSpeed >= 50 && run.obsSpeed <= 65, `obsSpeed ${run.obsSpeed}`);
    assert.ok(run.frames.length > 30, 'enough frames');
    assert.ok(run.contactTime !== null || run.missTime !== null, 'resolves to HIT or first-pass MISS');
    if (run.contactTime !== null) {
      hits++;
      assert.ok(run.contactTime > 1.5 && run.contactTime < 12.0, `realistic flight time ${run.contactTime}`);
      assert.ok(run.closest <= 2.0, `closest ${run.closest}`);
    } else {
      assert.ok(run.duration <= run.missTime + 1.05, 'ends promptly after first-pass miss');
    }
  }
  assert.ok(hits >= 5, `expected >= 5/15 honest first-pass hits, got ${hits}/15`);
});

test('target stays inside 160 degree OV5647 FOV during terminal vision phase', () => {
  const run = generateEngagement(42, { fps: 30, latency: 33 }, { maxVisionRange: 35, fovDeg: 160 });
  const terminal = run.frames.filter((f) => !f.confirmed && f.inRange);
  assert.ok(terminal.length > 0, 'enters 35m terminal phase');
  const inFovCount = terminal.filter((f) => f.inside).length;
  assert.ok(inFovCount / terminal.length >= 0.9, `FOV coverage ${inFovCount}/${terminal.length}`);
});

test('hybrid 3-layer target trajectory combines spline, fractal noise, and Singer-telegraph dynamics with bounded G', () => {
  const runs = [21, 37, 53, 89].map((seed) => generateEngagement(seed, { fps: 30, latency: 33 }));
  for (const run of runs) {
    assert.equal(run.evadeModel, 'spline+fbm+singer', 'uses 3-layer hybrid trajectory model');
    assert.ok(Array.isArray(run.switchIntervals) && run.switchIntervals.length >= 3, 'non-uniform telegraph switch intervals');
    // Verify intervals are genuinely non-uniform (not a fixed periodic clock).
    const minDt = Math.min(...run.switchIntervals);
    const maxDt = Math.max(...run.switchIntervals);
    assert.ok(maxDt - minDt > 0.12, `non-periodic telegraph intervals: ${minDt}..${maxDt}`);

    const pre = run.frames.filter((f) => !f.confirmed);
    const peakG = Math.max(...pre.map((f) => f.subjectLoadG));
    assert.ok(peakG > 2.0 && peakG <= 6.5, `physically bounded FPV G-load: ${peakG}`);

    const f0 = pre[0].subject;
    const chord = pre.at(-1).subject.clone().sub(f0).normalize();
    const latAxis = chord.clone().cross({ x: 0, y: 1, z: 0 }).normalize();
    const lats = pre.map((f) => f.subject.clone().sub(f0).dot(latAxis));
    const ys = pre.map((f) => f.subject.y);
    let latRev = 0, prevSign = 0;
    for (let i = 3; i < lats.length; i++) {
      const d = lats[i] - lats[i - 3];
      const sg = Math.abs(d) > 0.18 ? Math.sign(d) : 0;
      if (sg && prevSign && sg !== prevSign) latRev++;
      if (sg) prevSign = sg;
    }
    assert.ok(Math.max(...lats) - Math.min(...lats) >= 15, 'meaningful lateral 3D throw');
    assert.ok(Math.max(...ys) - Math.min(...ys) >= 10, 'meaningful vertical 3D throw');
    assert.ok(latRev >= 2, `multiple irregular lateral reversals (${latRev})`);

    // Target destination is strictly pinned to the interceptor's launch origin.
    assert.ok(run.launchOrigin && run.targetGoal, 'exposes launchOrigin and targetGoal');
    assert.ok(run.targetGoal.distanceTo(run.launchOrigin) < 1e-6, 'target aims directly at interceptor launch origin');
    assert.ok(run.curveEndpoint.distanceTo(run.launchOrigin) < 0.25, '3-layer composite curve converges onto launch origin');
  }
});

test('OGL_SINGER_FOV matches C++ float32 core within 1e-4 and guards singularities/fallbacks', () => {
  const G = 9.81;
  const aMax = 14.0 * G;
  const tol = 1e-4;
  const nearVec = (a, b, label) => {
    assert.ok(Math.abs(a.x - b[0]) <= tol, `${label} x: ${a.x} vs ${b[0]}`);
    assert.ok(Math.abs(a.y - b[1]) <= tol, `${label} y: ${a.y} vs ${b[1]}`);
    assert.ok(Math.abs(a.z - b[2]) <= tol, `${label} z: ${a.z} vs ${b[2]}`);
  };

  // Cross-validation Case 1: Nominal maneuvering (propagated 33 ms, inside deadzone)
  const prop1 = propagateTargetState(
    new Vector3(4.5, 18.0, -28.0),
    new Vector3(-14.0, 5.0, 28.0),
    new Vector3(22.0, -12.0, 3.0),
    0.033,
  );
  const res1 = computeOglSingerFovAccel({
    selfPos: new Vector3(0.0, 12.0, 0.0),
    selfVel: new Vector3(2.0, 4.0, -59.8),
    targetPos: prop1.pos,
    targetVel: prop1.vel,
    targetAccel: prop1.accel,
    selfAccel: new Vector3(10.0, -8.0, 0.0),
    selfBoresight: null,
    navConstant: 4.2,
    maxAccel: aMax,
    minEffectiveRange: 0.25,
  }, DEFAULT_OGL_PARAMS, true);
  nearVec(res1.aCmd, [-9.8566294, 136.7019806, 8.8142920], 'OGL_XVAL1');

  // Cross-validation Case 2: Near FOV edge (75 deg off boresight) with explicit boresight & selfAccel
  const res2 = computeOglSingerFovAccel({
    selfPos: new Vector3(0, 0, 0),
    selfVel: new Vector3(0, 0, -60.0),
    targetPos: new Vector3(14.4888874, 0.0, -3.8822857),
    targetVel: new Vector3(12.0, -3.0, 10.0),
    targetAccel: new Vector3(-8.0, 5.0, 0.0),
    selfAccel: new Vector3(-25.0, 4.0, 0.0),
    selfBoresight: new Vector3(0, 0, -1),
    navConstant: 4.2,
    maxAccel: aMax,
    minEffectiveRange: 0.25,
  }, DEFAULT_OGL_PARAMS, true);
  nearVec(res2.aCmd, [137.3332977, -1.3563036, 0.0], 'OGL_XVAL2');

  // Cross-validation Case 3: Collinear 180 deg behind boresight (norm_sq < 1e-8 guard)
  const res3 = computeOglSingerFovAccel({
    selfPos: new Vector3(0, 0, 0),
    selfVel: new Vector3(0, 0, -60.0),
    targetPos: new Vector3(0, 0, 10.0),
    targetVel: new Vector3(0, 0, -10.0),
    targetAccel: null,
    selfAccel: null,
    selfBoresight: new Vector3(0, 0, -1),
    navConstant: 4.2,
    maxAccel: aMax,
    minEffectiveRange: 0.25,
  }, DEFAULT_OGL_PARAMS, true);
  nearVec(res3.aCmd, [0.0, 0.0, 0.0], 'OGL_XVAL3');
  assert.ok(Number.isFinite(res3.aCmd.x) && Number.isFinite(res3.aCmd.y) && Number.isFinite(res3.aCmd.z));

  // Direct collinear barrier guard check
  const aBase = new Vector3(3.0, -2.0, 0.0);
  const aCol = applyFovBarrier(aBase, new Vector3(0, 0, 1), new Vector3(0, 0, -1), aMax, DEFAULT_OGL_PARAMS);
  assert.ok(aCol.distanceTo(aBase) < 1e-6);

  // Zero-velocity fallback (selfBoresight === null && ||v_m|| < 1e-3 -> u_r)
  const resZero = computeOglSingerFovAccel({
    selfPos: new Vector3(0, 0, 0),
    selfVel: new Vector3(0, 0, 0),
    targetPos: new Vector3(10, 2, -20),
    targetVel: new Vector3(0, 5, 10),
    targetAccel: null,
    selfAccel: null,
    selfBoresight: null,
    navConstant: 4.2,
    maxAccel: aMax,
    minEffectiveRange: 0.25,
  }, DEFAULT_OGL_PARAMS, true);
  assert.ok(Number.isFinite(resZero.aCmd.length()) && resZero.aCmd.length() <= aMax + 1e-3);
});

test('6-DoF adapter decouples u_cam from velocity u_m and produces bounded inertial accel', () => {
  const G = 9.81;
  const maxAccel = 14.0 * G;
  const body = { qBody: null, thrust: G };
  const aCmd = new Vector3(18.0, 4.0, -30.0);
  const vel = new Vector3(0.0, 0.0, -60.0);
  let last = null;
  for (let i = 0; i < 12; i++) {
    last = stepInterceptor6DoF(body, aCmd, vel, 1 / 120, {
      camTiltDeg: 25,
      attitudeTau: 0.04,
      thrustTau: 0.055,
      maxRateDegSec: 500,
      maxAccel,
    });
  }
  assert.ok(last.qBody && last.qCam && last.uCam && last.aActual, 'exposes attitude, camera quat, u_cam, and inertial accel');
  assert.ok(Number.isFinite(last.aActual.length()) && last.aActual.length() <= maxAccel + 1e-3, `bounded aActual: ${last.aActual.length()}`);
  const uVel = vel.clone().normalize();
  const sepDeg = Math.acos(Math.min(1, Math.max(-1, last.uCam.dot(uVel)))) * (180 / Math.PI);
  assert.ok(sepDeg > 1.0, `expected u_cam decoupled from velocity u_m (> 1 deg), got ${sepDeg.toFixed(2)} deg`);

  const run6 = generateEngagement(115, { fps: 30, latency: 33 }, {
    guidanceLaw: 'ogl_singer_fov',
    physicsMode: '6dof',
    camTiltDeg: 25,
  });
  assert.equal(run6.physicsMode, '6dof');
  assert.equal(run6.camTiltDeg, 25);
  assert.ok(run6.frames.length > 30);
  assert.ok(run6.frames[10].obsQuaternion && run6.frames[10].camQuaternion, 'frame carries obsQuaternion and camQuaternion');
});

test('first-pass miss terminates run cleanly with missTime instead of re-attacking', () => {
  const run = generateEngagement(1001, { fps: 30, latency: 33 }, {
    guidanceLaw: 'pp',
    physicsMode: '3dof',
    targetSpeed: 35,
    evasionG: 3.2,
    fovDeg: 90,
  });
  assert.equal(run.contactTime, null);
  assert.ok(run.missTime !== null && run.missTime > 0.5, `expected missTime set, got ${run.missTime}`);
  assert.ok(run.duration <= run.missTime + 1.05, `expected run to end ~1s after missTime (${run.duration} vs ${run.missTime})`);
  assert.equal(run.sampleAt(run.missTime + 0.1).missed, true);
});
