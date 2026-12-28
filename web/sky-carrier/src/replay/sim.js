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
  if (len > maxLen && len > 1e-6) {
    v.multiplyScalar(maxLen / len);
  }
  return v;
}

function segmentMinDist(a0, b0, a1, b1) {
  // Closest distance between relative position segments r0 = b0-a0 and r1 = b1-a1.
  const r0 = new Vector3().subVectors(b0, a0);
  const r1 = new Vector3().subVectors(b1, a1);
  const dr = new Vector3().subVectors(r1, r0);
  const denom = dr.lengthSq();
  if (denom < 1e-8) return r0.length();
  const s = MathUtils.clamp(-r0.dot(dr) / denom, 0, 1);
  return r0.addScaledVector(dr, s).length();
}

/**
 * Generates a full closed-loop stochastic engagement:
 * - Target FPV kamikaze drone: 28-38 m/s inbound, 30-120 m altitude,
 *   multi-stage 3.5-4.0G evasive state machine triggered within 80 m.
 * - Interceptor (XIAO + Grove Vision AI V2 + OV5647 160°):
 *   50-65 m/s, 3D APN guidance fed STRICTLY by 30Hz/33ms delayed Vision AI samples.
 */
export function generateEngagement(seed = Date.now(), timing = { fps: 30, latency: 33 }, sandbox = {}) {
  const rng = mulberry32(seed);
  const rand = (min, max) => min + rng() * (max - min);

  const guidanceLaw = sandbox.guidanceLaw || 'apn'; // 'pp' | 'png' | 'apn'
  const navConstant = MathUtils.clamp(Number.isFinite(sandbox.navConstant) ? sandbox.navConstant : 4.2, 2.0, 6.0);
  const fovDeg = MathUtils.clamp(Number.isFinite(sandbox.fovDeg) ? sandbox.fovDeg : halfAngle * 2, 60, 160);
  const fovHalfDeg = fovDeg * 0.5;
  const maxVisionRange = MathUtils.clamp(Number.isFinite(sandbox.maxVisionRange) ? sandbox.maxVisionRange : 35, 15, 60);
  const evadeG = MathUtils.clamp(Number.isFinite(sandbox.evasionG) ? sandbox.evasionG : 3.2, 1.0, 4.0);
  const tgtSpeed = MathUtils.clamp(Number.isFinite(sandbox.targetSpeed) ? sandbox.targetSpeed : rand(28, 38), 20, 50);

  // Randomized target initial conditions.
  const tgtAlt = rand(30, 120);
  const tgtDist = rand(185, 255);
  const entryAz = rand(-0.55, 0.55); // radians around -Z approach corridor
  const tgtPos = new Vector3(
    Math.sin(entryAz) * tgtDist,
    tgtAlt,
    -Math.cos(entryAz) * tgtDist
  );
  const defendedPoint = new Vector3(rand(-15, 15), Math.max(12, tgtAlt * 0.45), 0);
  const tgtVel = new Vector3().subVectors(defendedPoint, tgtPos).normalize().multiplyScalar(tgtSpeed);

  // Randomized interceptor initial conditions.
  const obsSpeed = rand(54, 64);
  const obsPos = new Vector3(0, 12, 0);
  // Compute initial mid-course INS cueing intercept point (no live cheating outside vision range).
  const initDist = obsPos.distanceTo(tgtPos);
  const initClosing = obsSpeed + tgtSpeed * 0.85;
  const tGoCue = initDist / Math.max(initClosing, 10);
  const insCuePoint = tgtPos.clone().addScaledVector(tgtVel, tGoCue);
  const obsVel = new Vector3().subVectors(insCuePoint, obsPos).normalize().multiplyScalar(obsSpeed);

  // Evasive maneuver parameters.
  const evadeModes = ['jink', 'corkscrew', 'dive_climb'];
  const evadeMode = evadeModes[Math.floor(rng() * evadeModes.length)];
  const evadeTriggerRange = 80;
  const jinkFreq = rand(1.8, 2.8);
  const corkFreq = rand(2.5, 3.8);
  const jinkSign = rng() < 0.5 ? -1 : 1;
  const climbSign = rng() < 0.5 ? -1 : 1;
  let evading = false;
  let evadeStart = 0;

  // Sensor delay queue (strictly delayed Vision AI detections).
  const fps = MathUtils.clamp(Number.isFinite(timing.fps) ? timing.fps : 30, 1, 120);
  const latencySec = MathUtils.clamp((Number.isFinite(timing.latency) ? timing.latency : 33) / 1000, 0, 0.5);
  const samplePeriod = 1 / fps;
  let nextCaptureTime = 0;
  const pendingQueue = [];

  let estTargetPos = null;
  let prevEstTargetPos = null;
  let prevEstTime = 0;
  let estTargetVel = new Vector3(0, 0, 0);
  let lastDetectionPos = null;
  let lastDetectionCaptureTime = null;
  let hadFovLoss = false;

  const frames = [];
  let contactTime = null;
  let closestRange = Infinity;
  let nextRecordTime = 0;
  let postContactEnd = MAX_DURATION;

  const maxObsAccel = 16.0 * G;

  const totalSteps = Math.floor(MAX_DURATION / SIM_DT);
  for (let step = 0; step <= totalSteps; step++) {
    const t = step * SIM_DT;

    // 1. Check real OV5647 dual-zone FOV cone + resolution-limited detection range.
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

    // 2. Capture delayed Vision AI sample at sensor FPS (strictly only when inside range & angle cone).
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

    // 3. Consume any detections whose inference latency has elapsed.
    while (pendingQueue.length > 0 && pendingQueue[0].releaseTime <= t + 1e-9) {
      const sample = pendingQueue.shift();
      if (estTargetPos) {
        const dtEst = sample.captureTime - prevEstTime;
        if (dtEst > 0.005) {
          const rawVel = new Vector3().subVectors(sample.pos, prevEstTargetPos).divideScalar(dtEst);
          clampVecLength(rawVel, 55);
          estTargetVel.lerp(rawVel, 0.55);
        }
      }
      prevEstTargetPos = sample.pos.clone();
      prevEstTime = sample.captureTime;
      estTargetPos = sample.pos.clone();
      lastDetectionPos = sample.pos.clone();
      lastDetectionCaptureTime = sample.captureTime;
    }

    // Propagate delayed estimate forward to current time for guidance.
    let predictedPos = null;
    if (estTargetPos) {
      const age = Math.min(0.25, Math.max(0, t - lastDetectionCaptureTime));
      predictedPos = estTargetPos.clone().addScaledVector(estTargetVel, age);
    }

    // 4. Target FPV evasive maneuver state machine.
    const tgtDir = tgtVel.clone().normalize();
    const rightAxis = new Vector3(0, 1, 0).cross(tgtDir);
    if (rightAxis.lengthSq() < 1e-5) rightAxis.set(1, 0, 0);
    rightAxis.normalize();
    const upAxis = new Vector3().crossVectors(tgtDir, rightAxis).normalize();

    let tgtAcc = new Vector3(0, 0, 0);
    if (!evading && trueRange <= Math.max(45, maxVisionRange * 1.15) && contactTime === null) {
      evading = true;
      evadeStart = t;
    }

    if (evading && contactTime === null) {
      const et = t - evadeStart;
      const burstAmp = evadeG * G;
      if (evadeMode === 'jink') {
        const phase = Math.sin(et * jinkFreq * Math.PI * 2) >= 0 ? 1 : -1;
        tgtAcc.addScaledVector(rightAxis, phase * jinkSign * burstAmp * 0.92);
        tgtAcc.addScaledVector(upAxis, Math.cos(et * 2.4) * burstAmp * 0.38);
      } else if (evadeMode === 'corkscrew') {
        const ang = et * corkFreq * Math.PI * 2 * jinkSign;
        tgtAcc.addScaledVector(rightAxis, Math.cos(ang) * burstAmp);
        tgtAcc.addScaledVector(upAxis, Math.sin(ang) * burstAmp);
      } else {
        // Sudden dive/climb + lateral snap.
        tgtAcc.addScaledVector(upAxis, climbSign * burstAmp * 0.85 * Math.cos(et * 1.4));
        tgtAcc.addScaledVector(rightAxis, jinkSign * burstAmp * 0.65 * Math.sin(et * 3.1));
      }
      // Keep above floor.
      if (tgtPos.y < 14 && tgtAcc.y < 0) tgtAcc.y = Math.abs(tgtAcc.y) + 2.0 * G;
    }

    // 5. Two-phase interceptor guidance:
    //    Phase 1 (Range > maxVisionRange): Mid-course INS approach toward initial cue point.
    //    Phase 2 (Vision Lock): Closed-loop 30Hz/33ms delayed terminal guidance.
    let obsAcc = new Vector3(0, 0, 0);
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

        const vClosingEff = Math.max(closing, obsSpeed * 0.6);
        const uRef = rVec.clone().normalize();
        const perpErr = uRef.clone().addScaledVector(obsAxis, -uRef.dot(obsAxis));

        if (guidanceLaw === 'pp') {
          obsAcc.copy(perpErr).multiplyScalar(navConstant * obsSpeed * 0.65);
        } else if (guidanceLaw === 'png') {
          const aPng = new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(navConstant * vClosingEff);
          obsAcc.copy(aPng);
        } else {
          const aPng = new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(navConstant * vClosingEff);
          obsAcc.copy(aPng).addScaledVector(perpErr, 48.0);
        }
        obsAcc.addScaledVector(obsAxis, -obsAcc.dot(obsAxis));
        clampVecLength(obsAcc, maxObsAccel);
      } else {
        // INS mid-course steering toward initial cue point (no live target tracking outside range).
        const rTrue = new Vector3().subVectors(tgtPos, obsPos);
        closing = -new Vector3().subVectors(tgtVel, obsVel).dot(rTrue.clone().normalize());
        const rCue = new Vector3().subVectors(insCuePoint, obsPos);
        if (rCue.lengthSq() > 1) {
          const uCue = rCue.normalize();
          const err = uCue.addScaledVector(obsAxis, -uCue.dot(obsAxis));
          obsAcc.copy(err).multiplyScalar(18.0);
          obsAcc.addScaledVector(obsAxis, -obsAcc.dot(obsAxis));
          clampVecLength(obsAcc, maxObsAccel * 0.5);
        }
      }
    }

    // 6. Record frame snapshot at 60 Hz for smooth playback/scrubbing.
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
        subjectLoadG: tgtLoadVec.length() / G,
        range: trueRange,
        closing,
        losRate,
        evading,
        evadeMode,
        // Visual snappy body roll/pitch rate (~500 deg/s) during FPV evasion.
        subjectSnapRate: evading ? 500 * Math.PI / 180 : 0,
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

    // 7. Semi-implicit Euler integration with swept closest-point intercept check.
    const prevObs = obsPos.clone();
    const prevTgt = tgtPos.clone();

    if (contactTime === null) {
      tgtVel.addScaledVector(tgtAcc, SIM_DT);
      if (tgtVel.lengthSq() > 1e-4) tgtVel.setLength(tgtSpeed);
      tgtPos.addScaledVector(tgtVel, SIM_DT);
      if (tgtPos.y < 8) {
        tgtPos.y = 8;
        if (tgtVel.y < 0) tgtVel.y = Math.abs(tgtVel.y) * 0.5;
      }

      obsVel.addScaledVector(obsAcc, SIM_DT);
      if (obsVel.lengthSq() > 1e-4) obsVel.setLength(obsSpeed);
      obsPos.addScaledVector(obsVel, SIM_DT);
      if (obsPos.y < 2) {
        obsPos.y = 2;
        if (obsVel.y < 0) obsVel.y = Math.abs(obsVel.y) * 0.3;
      }

      const stepClosest = segmentMinDist(prevObs, prevTgt, obsPos, tgtPos);
      if (stepClosest < closestRange) closestRange = stepClosest;
      if (t + SIM_DT > 0.5 && stepClosest <= INTERCEPT_RADIUS) {
        contactTime = t + SIM_DT;
        postContactEnd = Math.min(MAX_DURATION, contactTime + 2.0);
      }
    } else {
      // Coast gently after intercept confirmation so shockwave plays cleanly.
      obsPos.addScaledVector(obsVel, SIM_DT);
      tgtPos.addScaledVector(tgtVel, SIM_DT);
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
