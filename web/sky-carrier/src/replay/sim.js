import { MathUtils, Vector3 } from 'three';
import { halfAngle, noseOffset } from './vision.js';

const G = 9.81;
const SIM_DT = 1 / 120;
const RECORD_DT = 1 / 60;
const MAX_DURATION = 14.0;
const INTERCEPT_RADIUS = 2.0;

function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function clampVecLength(v, maxLen) {
  const len = v.length();
  if (len > maxLen && len > 1e-6) v.multiplyScalar(maxLen / len);
  return v;
}

function segmentMinDist(a0, b0, a1, b1) {
  const r0 = new Vector3().subVectors(b0, a0);
  const r1 = new Vector3().subVectors(b1, a1);
  const dr = new Vector3().subVectors(r1, r0);
  const denom = dr.lengthSq();
  if (denom < 1e-8) return r0.length();
  const s = MathUtils.clamp(-r0.dot(dr) / denom, 0, 1);
  return r0.addScaledVector(dr, s).length();
}

/**
 * Generates a closed-loop 3D stochastic engagement:
 * - Target FPV kamikaze drone: 28-38 m/s airspeed along a folded 3D switchback
 *   + vertical climb/dive S-weave curve (arc-length parameterized at exact tgtSpeed).
 * - Interceptor (XIAO + Grove Vision AI V2 + OV5647 160°):
 *   50-65 m/s, coarse 4 Hz mid-course cueing -> 30Hz/33ms delayed Vision AI 3D APN.
 */
export function generateEngagement(seed = Date.now(), timing = { fps: 30, latency: 33 }, sandbox = {}) {
  const rng = mulberry32(seed);
  const rand = (min, max) => min + rng() * (max - min);

  const guidanceLaw = sandbox.guidanceLaw || 'apn';
  const navConstant = MathUtils.clamp(Number.isFinite(sandbox.navConstant) ? sandbox.navConstant : 4.2, 2.0, 6.0);
  const fovDeg = MathUtils.clamp(Number.isFinite(sandbox.fovDeg) ? sandbox.fovDeg : halfAngle * 2, 60, 160);
  const fovHalfDeg = fovDeg * 0.5;
  const maxVisionRange = MathUtils.clamp(Number.isFinite(sandbox.maxVisionRange) ? sandbox.maxVisionRange : 35, 15, 60);
  const evadeG = MathUtils.clamp(Number.isFinite(sandbox.evasionG) ? sandbox.evasionG : 3.2, 1.0, 4.0);
  const tgtSpeed = MathUtils.clamp(Number.isFinite(sandbox.targetSpeed) ? sandbox.targetSpeed : rand(28, 38), 20, 50);

  // 240-290 m corridor so 4.2-5.6 s of flight packs 4-5 full 30-40 m 3D switchbacks + vertical waves!
  const tgtAlt = rand(44, 98);
  const tgtDist = rand(240, 290);
  const entryAz = rand(-0.42, 0.42);
  const tgtSpawn = new Vector3(
    Math.sin(entryAz) * tgtDist,
    tgtAlt,
    -Math.cos(entryAz) * tgtDist,
  );
  const defendedPoint = new Vector3(rand(-10, 10), MathUtils.clamp(tgtAlt * rand(0.65, 0.88), 24, 90), 15);

  const corridorVec = new Vector3().subVectors(defendedPoint, tgtSpawn);
  const corridorLen = corridorVec.length();
  const corridorDir = corridorVec.clone().divideScalar(corridorLen);
  const corridorRight = new Vector3(0, 1, 0).cross(corridorDir).normalize();
  const corridorUp = new Vector3().crossVectors(corridorDir, corridorRight).normalize();

  // Folded 3D switchback + inner S-ripple + vertical rollercoaster geometry (scales with Evasion G).
  const evadeModes = ['zigzag_3d', 'switchback_dive', 'corkscrew_weave'];
  const evadeMode = evadeModes[Math.floor(rng() * evadeModes.length)];
  const evadeScale = 0.35 + 0.22 * evadeG; // ~1.05 at default 3.2 G, 0.57 at 1.0 G, 1.23 at 4.0 G
  const latSign = rng() < 0.5 ? -1 : 1;
  const vertSign = rng() < 0.5 ? -1 : 1;

  const latAmp = rand(14.5, 19.5) * evadeScale;
  const vertAmp = rand(8.0, 12.0) * evadeScale;
  const zigCycles = rand(5.8, 7.2);
  const rippleCycles = zigCycles * rand(2.2, 2.7);
  const vertCycles = rand(6.8, 8.4);
  const phaseL = rand(0.15, 0.85);
  const phaseV = rand(0.4, 1.8);

  // Smooth C^2 parametric curve C(u) for u >= 0 along the inbound corridor.
  function curveAt(u) {
    // Softly ramp in from u=0 so C(0) === tgtSpawn cleanly, and gently taper past corridor end.
    const env = MathUtils.smoothstep(Math.min(u, 0.14) / 0.14, 0, 1) * (1 / (1 + 0.35 * Math.max(0, u - 0.85)));
    // Soft triangular/switchback wave (rounded corners, sweeping straightish legs + inner wiggle).
    const thL = u * zigCycles * Math.PI * 2 + phaseL;
    const swL = Math.atan(2.2 * Math.sin(thL)) / Math.atan(2.2);
    const wigL = 0.24 * Math.sin(u * rippleCycles * Math.PI * 2 + phaseL * 1.9);
    const lat = latSign * latAmp * env * (swL + wigL);

    const thV = u * vertCycles * Math.PI * 2 + phaseV;
    const swV = Math.sin(thV) + 0.28 * Math.sin(thV * 2.1 + 0.6);
    const vert = vertSign * vertAmp * env * swV;

    const p = tgtSpawn.clone()
      .addScaledVector(corridorDir, u * corridorLen)
      .addScaledVector(corridorRight, lat)
      .addScaledVector(corridorUp, vert);
    if (p.y < 10) p.y = 10 + 0.25 * (p.y - 10);
    return p;
  }

  function curveTangent(u) {
    const eps = 1e-4;
    const p0 = curveAt(Math.max(0, u - eps));
    const p1 = curveAt(u + eps);
    return p1.sub(p0).divideScalar(u >= eps ? 2 * eps : eps);
  }

  let uParam = 0;
  const tgtPos = curveAt(0);
  const initTan = curveTangent(0);
  const tgtVel = initTan.clone().normalize().multiplyScalar(tgtSpeed);
  const prevTgtVel = tgtVel.clone();

  // Interceptor initial conditions.
  const obsSpeed = rand(55, 64);
  const obsPos = new Vector3(0, 12, 0);
  const initLead = tgtPos.clone().addScaledVector(corridorDir, 45);
  const obsVel = new Vector3().subVectors(initLead, obsPos).normalize().multiplyScalar(obsSpeed);

  // Coarse 5 Hz mid-course cueing before 35 m onboard vision lock.
  const CUE_PERIOD = 0.20;
  let nextCueTime = 0;
  const cuePos = tgtPos.clone();
  const cueVel = tgtVel.clone();
  let cueTime = 0;

  // Onboard 30 Hz / 33 ms delayed Vision AI detection queue (terminal phase).
  const fps = MathUtils.clamp(Number.isFinite(timing.fps) ? timing.fps : 30, 1, 120);
  const latencySec = MathUtils.clamp((Number.isFinite(timing.latency) ? timing.latency : 33) / 1000, 0, 0.5);
  const samplePeriod = 1 / fps;
  let nextCaptureTime = 0;
  const pendingQueue = [];

  let estTargetPos = null;
  let prevEstTargetPos = null;
  let prevEstTime = 0;
  const estTargetVel = new Vector3();
  const prevEstVel = new Vector3();
  const estTargetAcc = new Vector3();
  let lastDetectionPos = null;
  let lastDetectionCaptureTime = null;
  let hadFovLoss = false;

  const frames = [];
  let contactTime = null;
  let closestRange = Infinity;
  let nextRecordTime = 0;
  const MAX_DURATION_SIM = 11.8;
  let postContactEnd = MAX_DURATION_SIM;

  const maxObsAccel = 24.0 * G;
  let tgtAcc = new Vector3();

  const totalSteps = Math.floor(MAX_DURATION_SIM / SIM_DT);
  for (let step = 0; step <= totalSteps; step++) {
    const t = step * SIM_DT;

    // 1. OV5647 FOV & range check.
    const obsAxis = obsVel.clone().normalize();
    const nose = obsPos.clone().addScaledVector(obsAxis, noseOffset);
    const toTarget = new Vector3().subVectors(tgtPos, nose);
    const trueRange = obsPos.distanceTo(tgtPos);
    const offBoresightDeg = MathUtils.radToDeg(obsAxis.angleTo(toTarget));
    const inAngle = offBoresightDeg <= fovHalfDeg + 1e-6;
    const inRange = trueRange <= maxVisionRange;
    const insideFov = inAngle && inRange;
    const inCore = inAngle && offBoresightDeg <= 30 && inRange;
    if (inRange && !inAngle && contactTime === null) hadFovLoss = true;
    const seekerPhase = insideFov ? 'VISION LOCK (OV5647)' : 'SEARCHING / INS APPROACH';

    // 2a. Coarse mid-course cue update while outside onboard vision range.
    if (!inRange && t + 1e-9 >= nextCueTime) {
      cuePos.copy(tgtPos);
      // Mid-course radar smooths rapid jinks into net corridor track + current velocity blend.
      cueVel.copy(corridorDir).multiplyScalar(tgtSpeed * 0.55).addScaledVector(tgtVel, 0.45);
      cueTime = t;
      nextCueTime += CUE_PERIOD;
    }

    // 2b. Onboard Vision AI sample capture (strictly inside FOV + maxVisionRange).
    if (t + 1e-9 >= nextCaptureTime) {
      if (insideFov) {
        pendingQueue.push({
          captureTime: t,
          releaseTime: t + latencySec,
          pos: tgtPos.clone(),
        });
      }
      nextCaptureTime += samplePeriod;
    }

    // 3. Consume delayed Vision AI detections & estimate target vel + accel for APN.
    while (pendingQueue.length > 0 && pendingQueue[0].releaseTime <= t + 1e-9) {
      const sample = pendingQueue.shift();
      if (estTargetPos) {
        const dtEst = sample.captureTime - prevEstTime;
        if (dtEst > 0.005) {
          const rawVel = new Vector3().subVectors(sample.pos, prevEstTargetPos).divideScalar(dtEst);
          clampVecLength(rawVel, 60);
          prevEstVel.copy(estTargetVel);
          if (estTargetVel.lengthSq() < 1e-3) estTargetVel.copy(rawVel);
          else estTargetVel.lerp(rawVel, 0.68);

          const rawAcc = new Vector3().subVectors(estTargetVel, prevEstVel).divideScalar(dtEst);
          clampVecLength(rawAcc, 8.0 * G);
          estTargetAcc.lerp(rawAcc, 0.5);
        }
      } else {
        estTargetVel.copy(cueVel);
      }
      prevEstTargetPos = sample.pos.clone();
      prevEstTime = sample.captureTime;
      estTargetPos = sample.pos.clone();
      lastDetectionPos = sample.pos.clone();
      lastDetectionCaptureTime = sample.captureTime;
    }

    let predictedPos = null;
    if (estTargetPos) {
      const age = Math.min(0.25, Math.max(0, t - lastDetectionCaptureTime));
      predictedPos = estTargetPos.clone()
        .addScaledVector(estTargetVel, age)
        .addScaledVector(estTargetAcc, 0.5 * age * age);
    }

    // 4. Two-phase interceptor guidance:
    let obsAcc = new Vector3();
    let losRate = null;
    let closing = 0;

    if (contactTime === null) {
      if (insideFov && predictedPos) {
        const rVec = new Vector3().subVectors(predictedPos, obsPos);
        const dist = Math.max(rVec.length(), 0.25);
        const uR = rVec.clone().divideScalar(dist);
        const vRel = new Vector3().subVectors(estTargetVel, obsVel);
        closing = -vRel.dot(uR);
        const omegaLos = new Vector3().crossVectors(rVec, vRel).divideScalar(dist * dist);
        losRate = omegaLos.length();

        const vClosingEff = Math.max(closing, obsSpeed * 0.7);
        const perpErr = uR.clone().addScaledVector(obsAxis, -uR.dot(obsAxis));

        if (guidanceLaw === 'pp') {
          obsAcc.copy(perpErr).multiplyScalar(navConstant * obsSpeed * 0.75);
        } else if (guidanceLaw === 'png') {
          obsAcc.copy(new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(navConstant * vClosingEff));
        } else {
          const aPng = new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(navConstant * vClosingEff);
          const aTgtPerp = estTargetAcc.clone().addScaledVector(uR, -estTargetAcc.dot(uR));
          obsAcc.copy(aPng)
            .addScaledVector(aTgtPerp, 0.5 * navConstant)
            .addScaledVector(perpErr, 54.0);
        }
        obsAcc.addScaledVector(obsAxis, -obsAcc.dot(obsAxis));
        clampVecLength(obsAcc, maxObsAccel);
      } else {
        const cueAge = Math.min(0.5, Math.max(0, t - cueTime));
        const cuePred = cuePos.clone().addScaledVector(cueVel, cueAge);
        const rVec = new Vector3().subVectors(cuePred, obsPos);
        const dist = Math.max(rVec.length(), 1.0);
        const uR = rVec.clone().divideScalar(dist);
        const vRel = new Vector3().subVectors(cueVel, obsVel);
        closing = -vRel.dot(uR);
        const omegaLos = new Vector3().crossVectors(rVec, vRel).divideScalar(dist * dist);
        const vClosingEff = Math.max(closing, obsSpeed * 0.65);
        const perpErr = uR.clone().addScaledVector(obsAxis, -uR.dot(obsAxis));

        obsAcc.copy(new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(4.0 * vClosingEff))
          .addScaledVector(perpErr, 32.0);
        obsAcc.addScaledVector(obsAxis, -obsAcc.dot(obsAxis));
        clampVecLength(obsAcc, maxObsAccel * 0.82);
      }
    }

    const evading = contactTime === null;

    // 5. Record 60 Hz playback frame.
    if (t + 1e-9 >= nextRecordTime) {
      const obsLoadVec = obsAcc.clone().add(new Vector3(0, G, 0));
      const tgtLoadVec = tgtAcc.clone().add(new Vector3(0, G, 0));
      frames.push({
        time: t,
        observer: obsPos.clone(),
        subject: tgtPos.clone(),
        observerVelocity: obsVel.clone(),
        subjectVelocity: tgtVel.clone(),
        observerSpeed: obsVel.length(),
        subjectSpeed: tgtVel.length(),
        observerLoadG: obsLoadVec.length() / G,
        subjectLoadG: Math.min(9.5, tgtLoadVec.length() / G),
        range: trueRange,
        closing,
        losRate,
        evading,
        evadeMode,
        subjectSnapRate: evading ? (460 * Math.PI) / 180 : 0,
        detection: insideFov && lastDetectionPos ? lastDetectionPos.clone() : null,
        detectionAgeMs: insideFov && lastDetectionCaptureTime !== null ? (t - lastDetectionCaptureTime) * 1000 : null,
        inside: insideFov,
        inAngle,
        inRange,
        inCore,
        seekerPhase,
        angle: offBoresightDeg,
        nose,
        confirmed: contactTime !== null,
      });
      nextRecordTime += RECORD_DT;
    }

    if (t >= postContactEnd) break;

    // 6. Advance target along arc-length parameterized 3D switchback curve & integrate interceptor.
    const prevObs = obsPos.clone();
    const prevTgt = tgtPos.clone();

    if (contactTime === null) {
      // Exact arc-length step ds = tgtSpeed * SIM_DT via 2-stage RK2 on du/ds = 1 / ||C'(u)||.
      const d1 = curveTangent(uParam);
      const du1 = (tgtSpeed * SIM_DT) / Math.max(d1.length(), 1.0);
      const dMid = curveTangent(uParam + 0.5 * du1);
      const du = (tgtSpeed * SIM_DT) / Math.max(dMid.length(), 1.0);
      uParam += du;

      const nextPos = curveAt(uParam);
      prevTgtVel.copy(tgtVel);
      tgtVel.subVectors(nextPos, tgtPos).divideScalar(SIM_DT);
      if (tgtVel.lengthSq() > 1e-4) tgtVel.setLength(tgtSpeed);
      tgtAcc.subVectors(tgtVel, prevTgtVel).divideScalar(SIM_DT);
      tgtPos.copy(nextPos);

      obsVel.addScaledVector(obsAcc, SIM_DT);
      if (obsVel.lengthSq() > 1e-4) obsVel.setLength(obsSpeed);
      obsPos.addScaledVector(obsVel, SIM_DT);
      if (obsPos.y < 3) {
        obsPos.y = 3;
        if (obsVel.y < 0) obsVel.y = Math.abs(obsVel.y) * 0.3;
      }

      const stepClosest = segmentMinDist(prevObs, prevTgt, obsPos, tgtPos);
      if (stepClosest < closestRange) closestRange = stepClosest;
      if (t + SIM_DT > 0.5 && stepClosest <= INTERCEPT_RADIUS) {
        contactTime = t + SIM_DT;
        postContactEnd = Math.min(MAX_DURATION_SIM, contactTime + 1.4);
      }
    } else {
      obsPos.addScaledVector(obsVel, SIM_DT);
      tgtPos.addScaledVector(tgtVel, SIM_DT);
      tgtAcc.set(0, 0, 0);
    }
  }

  const finalDuration = frames.length > 0 ? frames[frames.length - 1].time : 1.0;
  const outcome = contactTime !== null ? 'HIT' : (hadFovLoss ? 'OUT_OF_FOV' : 'MISSED');
  return {
    seed,
    guidanceLaw,
    navConstant,
    fovDeg,
    maxVisionRange,
    evasionG: evadeG,
    evadeMode,
    tgtSpeed,
    obsSpeed,
    tgtAlt,
    contactTime,
    outcome,
    closest: closestRange,
    duration: finalDuration,
    frames,
    sampleAt(time) {
      if (frames.length === 0) return null;
      const t = MathUtils.clamp(time, 0, finalDuration);
      const idxF = t / RECORD_DT;
      const i0 = Math.min(frames.length - 1, Math.floor(idxF));
      const i1 = Math.min(frames.length - 1, i0 + 1);
      const f0 = frames[i0];
      const f1 = frames[i1];
      const a = i1 === i0 ? 0 : MathUtils.clamp((t - f0.time) / Math.max(f1.time - f0.time, 1e-6), 0, 1);
      return {
        ...f0,
        time: t,
        observer: new Vector3().lerpVectors(f0.observer, f1.observer, a),
        subject: new Vector3().lerpVectors(f0.subject, f1.subject, a),
        observerVelocity: new Vector3().lerpVectors(f0.observerVelocity, f1.observerVelocity, a),
        subjectVelocity: new Vector3().lerpVectors(f0.subjectVelocity, f1.subjectVelocity, a),
        observerSpeed: MathUtils.lerp(f0.observerSpeed, f1.observerSpeed, a),
        subjectSpeed: MathUtils.lerp(f0.subjectSpeed, f1.subjectSpeed, a),
        observerLoadG: MathUtils.lerp(f0.observerLoadG, f1.observerLoadG, a),
        subjectLoadG: MathUtils.lerp(f0.subjectLoadG, f1.subjectLoadG, a),
        range: MathUtils.lerp(f0.range, f1.range, a),
        closing: MathUtils.lerp(f0.closing, f1.closing, a),
        angle: MathUtils.lerp(f0.angle, f1.angle, a),
        nose: new Vector3().lerpVectors(f0.nose, f1.nose, a),
        closest: closestRange,
        confirmed: contactTime !== null && t >= contactTime,
      };
    },
  };
}
