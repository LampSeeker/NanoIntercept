import { CatmullRomCurve3, MathUtils, Matrix4, Quaternion, Vector3 } from 'three';
import { halfAngle, noseOffset } from './vision.js';
import { residualMlpForward, RESIDUAL_MAX_ACCEL_MPS2 } from './residual_mlp_weights.js';

const G = 9.81;
const SIM_DT = 1 / 120;
const RECORD_DT = 1 / 60;
const MAX_DURATION = 11.8;
const INTERCEPT_RADIUS = 2.0;

export const DEFAULT_OGL_PARAMS = Object.freeze({
  autopilotTau: 0.055,
  tGoMin: 0.12,
  maxGainMult: 1.85,
  singerTauM: 0.32,
  fovHalfAngleRad: (80 * Math.PI) / 180,
  fovDeadzoneRatio: 0.80,
  fovBarrierGain: 0.75,
  closingFloorRatio: 0.50,
  minEffectiveRange: 0.25,
});

function smoothstepUnit(x) {
  const c = MathUtils.clamp(x, 0, 1);
  return c * c * (3 - 2 * c);
}

/**
 * 2nd-order kinematic state propagation for vision inference/transport latency compensation.
 * Mirrors guidance::core::propagate_target_state() in src/cpp/core/guidance_3d_core.cpp.
 */
export function propagateTargetState(detPos, detVel, detAccel, latencySec, maxLatencySec = 0.20) {
  const dtMax = Math.max(maxLatencySec, 0);
  const dt = MathUtils.clamp(latencySec, 0, dtMax);
  const accel = detAccel ? detAccel.clone() : new Vector3();
  const pos = detPos.clone()
    .addScaledVector(detVel, dt)
    .addScaledVector(accel, 0.5 * dt * dt);
  const vel = detVel.clone().addScaledVector(accel, dt);
  return { pos, vel, accel };
}

/**
 * Closed-form 1-constraint KKT FOV barrier with an inner deadzone (default 80% of half FOV).
 * Mirrors GuidanceController3DCore::apply_fov_barrier() in src/cpp/core/guidance_3d_core.cpp.
 */
export function applyFovBarrier(aBase, uR, uCam, aMax, params = DEFAULT_OGL_PARAMS) {
  const thetaMax = Math.max(params.fovHalfAngleRad ?? DEFAULT_OGL_PARAMS.fovHalfAngleRad, 1e-3);
  const deadzone = MathUtils.clamp(params.fovDeadzoneRatio ?? DEFAULT_OGL_PARAMS.fovDeadzoneRatio, 0, 0.99);
  const thetaOn = thetaMax * deadzone;
  const cosTheta = MathUtils.clamp(uCam.dot(uR), -1, 1);
  const out = aBase.clone();
  if (cosTheta >= Math.cos(thetaOn)) {
    return clampVecLength(out, aMax);
  }

  const theta = Math.acos(cosTheta);
  const denom = Math.max(thetaMax - thetaOn, 1e-4);
  const eta = MathUtils.clamp((theta - thetaOn) / denom, 0, 1);

  const pullRaw = uR.clone().addScaledVector(uCam, -uR.dot(uCam));
  const pullNormSq = pullRaw.lengthSq();
  if (pullNormSq < 1e-8) {
    return clampVecLength(out, aMax);
  }

  const dHatPull = pullRaw.divideScalar(Math.sqrt(pullNormSq));
  const gain = params.fovBarrierGain ?? DEFAULT_OGL_PARAMS.fovBarrierGain;
  const reqInward = gain * aMax - out.dot(dHatPull);
  if (reqInward <= 0) {
    return clampVecLength(out, aMax);
  }
  return clampVecLength(out.addScaledVector(dHatPull, eta * eta * reqInward), aMax);
}

/**
 * Pure 3D Zarchan 1st-order lag OGL + Singer switchback decay + optional KKT FOV barrier.
 * Mirrors GuidanceController3DCore::compute_pursuit_accel(..., GuidanceMode::OglSingerFov, ...).
 */
export function computeOglSingerFovAccel(input, params = DEFAULT_OGL_PARAMS, applyBarrier = true) {
  const {
    selfPos,
    selfVel,
    targetPos,
    targetVel,
    targetAccel = null,
    selfAccel = null,
    selfBoresight = null,
    navConstant = 4.2,
    maxAccel = 14.0 * G,
    minEffectiveRange = params.minEffectiveRange ?? 0.25,
  } = input;

  const rVec = new Vector3().subVectors(targetPos, selfPos);
  const dist = Math.max(rVec.length(), 1e-3);
  const uR = rVec.clone().divideScalar(dist);

  const vRel = new Vector3().subVectors(targetVel, selfVel);
  const vClosing = -vRel.dot(uR);
  const omegaLos = new Vector3().crossVectors(rVec, vRel).divideScalar(dist * dist);

  const effDist = Math.max(dist, minEffectiveRange);
  const omegaLosCmd = new Vector3().crossVectors(rVec, vRel).divideScalar(effDist * effDist);
  const terminalTaper = Math.min(1, dist / Math.max(minEffectiveRange, 1e-3));

  const selfSpeed = selfVel.length();
  const uM = selfSpeed > 1e-3 ? selfVel.clone().divideScalar(selfSpeed) : uR.clone();

  let uCam = uM;
  if (selfBoresight) {
    const bNormSq = selfBoresight.lengthSq();
    if (bNormSq > 1e-8) {
      uCam = selfBoresight.clone().divideScalar(Math.sqrt(bNormSq));
    }
  }

  const closingFloor = params.closingFloorRatio ?? DEFAULT_OGL_PARAMS.closingFloorRatio;
  const vClosingEff = Math.max(vClosing, 1.0, closingFloor * selfSpeed);
  const tGo = dist / vClosingEff;

  const tGoMin = Math.max(params.tGoMin ?? DEFAULT_OGL_PARAMS.tGoMin, 1e-3);
  const tau = params.autopilotTau ?? DEFAULT_OGL_PARAMS.autopilotTau;
  const maxGainMult = Math.max(params.maxGainMult ?? DEFAULT_OGL_PARAMS.maxGainMult, 1.0);
  let gammaClamped = 1.0;
  let kLag = 0.0;
  let sBlend = 0.0;

  if (tau > 1e-4) {
    const xMin = Math.max(tGoMin / tau, 1.5);
    const xEval = Math.max(tGo / tau, xMin);
    const e1 = Math.exp(-xEval);
    const e2 = e1 * e1;
    const gX = e1 + xEval - 1.0;
    const x2 = xEval * xEval;
    const x3 = x2 * xEval;
    const num = 2.0 * x2 * gX;
    const den = 2.0 * x3 + 3.0 + 6.0 * xEval - 6.0 * x2 - 12.0 * xEval * e1 - 3.0 * e2;
    if (den > 1e-6) {
      gammaClamped = MathUtils.clamp(num / den, 1.0, maxGainMult);
      kLag = gX / x2;
    }
    sBlend = smoothstepUnit((tGo - 0.25 * tGoMin) / (0.75 * tGoMin));
  }

  const nEff = navConstant * (1.0 + sBlend * (gammaClamped - 1.0));
  const aRaw = new Vector3().crossVectors(omegaLosCmd, uM).multiplyScalar(nEff * vClosingEff);

  if (selfAccel && sBlend > 0 && kLag > 0) {
    const aMPerp = selfAccel.clone().addScaledVector(uM, -selfAccel.dot(uM));
    aRaw.addScaledVector(aMPerp, -(sBlend * nEff * kLag));
  }
  if (targetAccel) {
    const aTgtPerp = targetAccel.clone().addScaledVector(uR, -targetAccel.dot(uR));
    const tauM = params.singerTauM ?? DEFAULT_OGL_PARAMS.singerTauM;
    const singerDecay = tauM > 1e-4 ? Math.exp(-tGo / tauM) : 0.0;
    aRaw.addScaledVector(aTgtPerp, 0.5 * nEff * singerDecay);
  }

  const a0 = aRaw.addScaledVector(uM, -aRaw.dot(uM)).multiplyScalar(terminalTaper);
  const aCmd = applyBarrier ? applyFovBarrier(a0, uR, uCam, maxAccel, params) : a0;
  return { aCmd, omegaLos, vClosing, tGo, nEff, uR, uCam };
}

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

// Layer 2: Seeded 1D Perlin gradient noise + 3-octave FBM.
function createFbm1D(rng) {
  const N = 64;
  const grads = Float64Array.from({ length: N }, () => rng() * 2 - 1);
  const noise1 = (x) => {
    const xi = Math.floor(x);
    const xf = x - xi;
    const i0 = ((xi % N) + N) % N;
    const i1 = (i0 + 1) % N;
    const u = xf * xf * xf * (xf * (xf * 6 - 15) + 10);
    return MathUtils.lerp(grads[i0] * xf, grads[i1] * (xf - 1), u) * 2.0;
  };
  return (x) => 0.58 * noise1(x) + 0.28 * noise1(x * 2.13 + 11.7) + 0.14 * noise1(x * 4.39 + 29.3);
}

// Layer 3: Pre-integrated continuous Singer (1st-order Gauss-Markov) + Poisson Random Telegraph process
// sampled onto a dense C^2 cubic-Hermite lookup along normalized path parameter u in [0, 1].
function createSingerTelegraphField(rng, evadeG) {
  const M = 160;
  const dt = 0.06;
  const tau = 0.26;
  const evadeScale = 0.35 + 0.20 * evadeG;
  const switchIntervals = [];
  const latSamples = new Float64Array(M + 1);
  const vertSamples = new Float64Array(M + 1);

  let nextSwitch = 0;
  let latSign = rng() < 0.5 ? -1 : 1;
  let vertSign = rng() < 0.5 ? -1 : 1;
  let cmdLat = 0, cmdVert = 0;
  let aLat = 0, aVert = 0;
  let vLat = 0, vVert = 0;
  let pLat = 0, pVert = 0;

  const randNormal = () => Math.sqrt(-2 * Math.log(Math.max(1e-6, rng()))) * Math.cos(2 * Math.PI * rng());

  for (let i = 0; i <= M; i++) {
    const t = i * dt;
    if (t >= nextSwitch) {
      const interval = MathUtils.clamp(-0.46 * Math.log(Math.max(1e-4, rng())), 0.20, 1.35);
      switchIntervals.push(Number(interval.toFixed(3)));
      latSign = rng() < 0.78 ? -latSign : latSign;
      vertSign = rng() < 0.75 ? -vertSign : vertSign;
      const burst = (14.0 + 5.5 * evadeG);
      cmdLat = latSign * (0.5 + 0.5 * rng()) * burst;
      cmdVert = vertSign * (0.45 + 0.55 * rng()) * burst * 0.78;
      nextSwitch = t + interval;
    }
    const noise = 4.5 * evadeScale * Math.sqrt(dt);
    aLat += ((cmdLat - aLat) / tau) * dt + randNormal() * noise;
    aVert += ((cmdVert - aVert) / tau) * dt + randNormal() * noise * 0.85;
    // Damped transverse oscillator integrates Singer acceleration into bounded +/-6-9 m irregular jinks.
    vLat += (aLat - 6.5 * pLat - 3.0 * vLat) * dt;
    vVert += (aVert - 7.5 * pVert - 3.2 * vVert) * dt;
    pLat += vLat * dt;
    pVert += vVert * dt;
    latSamples[i] = pLat;
    vertSamples[i] = pVert;
  }

  const evalHermite = (arr, u) => {
    const x = MathUtils.clamp(u, 0, 1) * M;
    const i = Math.min(M - 1, Math.floor(x));
    const f = x - i;
    const p0 = arr[Math.max(0, i - 1)];
    const p1 = arr[i];
    const p2 = arr[i + 1];
    const p3 = arr[Math.min(M, i + 2)];
    const m1 = 0.5 * (p2 - p0);
    const m2 = 0.5 * (p3 - p1);
    const f2 = f * f, f3 = f2 * f;
    return (2 * f3 - 3 * f2 + 1) * p1 + (f3 - 2 * f2 + f) * m1 + (-2 * f3 + 3 * f2) * p2 + (f3 - f2) * m2;
  };

  return {
    switchIntervals,
    latAt: (u) => evalHermite(latSamples, u),
    vertAt: (u) => evalHermite(vertSamples, u),
  };
}

/**
 * Lightweight 6-DoF attitude/thrust adapter for the interceptor (body +Y thrust, -Z forward, +X right).
 * Decouples the tilted FPV camera boresight (uCam) from velocity (uM) and outputs gravity-compensated inertial accel.
 */
export function stepInterceptor6DoF(body, aCmd, obsVel, dt, opts = {}) {
  const camTiltDeg = MathUtils.clamp(Number.isFinite(opts.camTiltDeg) ? opts.camTiltDeg : 25, 0, 45);
  const attitudeTau = Math.max(opts.attitudeTau ?? 0.02, 1e-3);
  const thrustTau = Math.max(opts.thrustTau ?? 0.03, 1e-3);
  const maxRateRad = MathUtils.degToRad(Math.max(opts.maxRateDegSec ?? 1000, 10));
  const maxAccel = opts.maxAccel ?? 14.0 * G;

  const fDes = new Vector3(aCmd.x, aCmd.y + G, aCmd.z);
  const tDes = Math.max(fDes.length(), 0.25 * G);
  const yB = fDes.clone().divideScalar(tDes);

  // Align horizontal heading with interceptor velocity (fallback -Z).
  let hDir = new Vector3(obsVel.x, 0, obsVel.z);
  if (hDir.lengthSq() < 1e-4) hDir.set(0, 0, -1);
  else hDir.normalize();

  let xB = new Vector3().crossVectors(hDir, yB);
  if (xB.lengthSq() < 1e-6) {
    xB.set(1, 0, 0);
  } else {
    xB.normalize();
  }
  const zB = new Vector3().crossVectors(xB, yB).normalize();
  const rotMat = new Matrix4().makeBasis(xB, yB, zB);
  const qDes = new Quaternion().setFromRotationMatrix(rotMat);

  if (!body.qBody) {
    body.qBody = qDes.clone();
    body.omegaBody = new Vector3();
  } else {
    const prevQ = body.qBody.clone();
    const alphaAtt = 1 - Math.exp(-dt / attitudeTau);
    const angle = body.qBody.angleTo(qDes);
    const maxStep = maxRateRad * dt;
    const stepFrac = angle > 1e-6 ? Math.min(alphaAtt, maxStep / angle) : 1;
    body.qBody.slerp(qDes, stepFrac).normalize();
    const dq = prevQ.clone().invert().multiply(body.qBody);
    if (dq.w < 0) { dq.x = -dq.x; dq.y = -dq.y; dq.z = -dq.z; dq.w = -dq.w; }
    const sinHalf = Math.hypot(dq.x, dq.y, dq.z);
    if (sinHalf > 1e-8) {
      const rotAng = 2 * Math.atan2(sinHalf, dq.w);
      const scale = rotAng / (sinHalf * dt);
      body.omegaBody = new Vector3(dq.x * scale, dq.y * scale, dq.z * scale);
    } else {
      body.omegaBody = new Vector3();
    }
  }

  if (!Number.isFinite(body.thrust)) body.thrust = tDes;
  const alphaThrust = 1 - Math.exp(-dt / thrustTau);
  body.thrust += (tDes - body.thrust) * alphaThrust;

  // Actual inertial acceleration (thrust along body +Y, minus gravity).
  const aActual = new Vector3(0, body.thrust, 0).applyQuaternion(body.qBody);
  aActual.y -= G;
  clampVecLength(aActual, maxAccel);

  // Tilted FPV camera quaternion (+tilt around body +X pitches nose -Z upward toward +Y).
  const qTilt = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), MathUtils.degToRad(camTiltDeg));
  const qCam = body.qBody.clone().multiply(qTilt).normalize();
  const uCam = new Vector3(0, 0, -1).applyQuaternion(qCam).normalize();

  return { qBody: body.qBody.clone(), qCam, uCam, aActual, omegaBody: body.omegaBody.clone(), fDesUnit: yB };
}

/**
 * Generates a closed-loop 3D stochastic engagement combining all 3 non-periodic algorithms:
 *  1. Non-uniform random 3D switchback control points + Centripetal Catmull-Rom Spline.
 *  2. 3-octave seeded Perlin fractal noise (FBM) superimposed along the spline.
 *  3. Continuous Singer (1st-order Gauss-Markov) + Poisson Random Telegraph burst jink field,
 *     flown with realistic FPV corner-braking airspeed modulation so tight 3D switchbacks stay <= 6.2 G.
 */
export function generateEngagement(seed = Date.now(), timing = { fps: 30, latency: 33 }, sandbox = {}) {
  const rng = mulberry32(seed);
  const rand = (min, max) => min + rng() * (max - min);

  const guidanceLaw = sandbox.guidanceLaw || 'ogl_singer_fov';
  const physicsMode = sandbox.physicsMode === '6dof' ? '6dof' : '3dof';
  const camTiltDeg = MathUtils.clamp(Number.isFinite(sandbox.camTiltDeg) ? sandbox.camTiltDeg : 25, 0, 45);
  const navConstant = MathUtils.clamp(Number.isFinite(sandbox.navConstant) ? sandbox.navConstant : 4.2, 2.0, 6.0);
  const fovDeg = MathUtils.clamp(Number.isFinite(sandbox.fovDeg) ? sandbox.fovDeg : halfAngle * 2, 60, 160);
  const fovHalfDeg = fovDeg * 0.5;
  const singerTauM = MathUtils.clamp(Number.isFinite(sandbox.singerTauM) ? sandbox.singerTauM : DEFAULT_OGL_PARAMS.singerTauM, 0.10, 1.50);
  const maxVisionRange = MathUtils.clamp(Number.isFinite(sandbox.maxVisionRange) ? sandbox.maxVisionRange : 35, 15, 60);
  const evadeG = MathUtils.clamp(Number.isFinite(sandbox.evasionG) ? sandbox.evasionG : 1.5, 1.0, 4.0);
  const tgtSpeed = MathUtils.clamp(Number.isFinite(sandbox.targetSpeed) ? sandbox.targetSpeed : rand(28, 38), 20, 50);

  const launchOrigin = new Vector3(0, 12, 0);
  const tgtAlt = rand(46, 94);
  const tgtDist = rand(235, 285);
  const entryAz = rand(-0.38, 0.38);
  const tgtSpawn = new Vector3(
    Math.sin(entryAz) * tgtDist,
    tgtAlt,
    -Math.cos(entryAz) * tgtDist,
  );
  // Target kamikaze destination is always the exact origin where the interceptor launches.
  const defendedPoint = launchOrigin.clone();

  const corridorVec = new Vector3().subVectors(defendedPoint, tgtSpawn);
  const corridorLen = corridorVec.length();
  const corridorDir = corridorVec.clone().divideScalar(corridorLen);
  const corridorRight = new Vector3(0, 1, 0).cross(corridorDir).normalize();
  const corridorUp = new Vector3().crossVectors(corridorDir, corridorRight).normalize();

  const evadeScale = 0.34 + 0.20 * evadeG;

  // --- LAYER 1: Non-uniform random 3D switchback control points converging onto launchOrigin ---
  const ctrlPts = [tgtSpawn.clone()];
  let uCursor = 0;
  let latSide = rng() < 0.5 ? -1 : 1;
  let vertSide = rng() < 0.5 ? -1 : 1;
  while (uCursor < 0.88) {
    uCursor += rand(0.058, 0.102);
    if (uCursor >= 0.92) break;
    // Alternate first 3 switchbacks cleanly, then allow 15% asymmetric double-feints.
    latSide = (ctrlPts.length <= 3 || rng() < 0.85) ? -latSide : latSide;
    vertSide = rng() < 0.84 ? -vertSide : vertSide;
    // Funnel envelope toward 0 as u -> 1 so the kamikaze drone dives straight into launchOrigin.
    const funnel = 1 - 0.72 * MathUtils.smoothstep(uCursor, 0.55, 0.95);
    const latThrow = latSide * rand(13.5, 23.5) * evadeScale * funnel;
    const vertThrow = vertSide * rand(8.0, 15.5) * evadeScale * funnel;
    const pt = tgtSpawn.clone()
      .addScaledVector(corridorDir, uCursor * corridorLen)
      .addScaledVector(corridorRight, latThrow)
      .addScaledVector(corridorUp, vertThrow);
    pt.y = MathUtils.clamp(pt.y, 12, 126);
    ctrlPts.push(pt);
  }
  ctrlPts.push(defendedPoint.clone());
  const macroSpline = new CatmullRomCurve3(ctrlPts, false, 'centripetal', 0.5);

  // --- LAYER 2: 3-Octave Seeded Perlin FBM ---
  const fbmLat = createFbm1D(rng);
  const fbmVert = createFbm1D(rng);

  // --- LAYER 3: Singer (Ornstein-Uhlenbeck) + Poisson Random Telegraph Field ---
  const singerField = createSingerTelegraphField(rng, evadeG);
  const { switchIntervals } = singerField;

  // Composite 3-layer 3D curve C(u): Spline(u) + PerlinFBM(u) + SingerTelegraph(u), converging to launchOrigin at u = 1.
  function compositeCurveAt(u) {
    const uc = MathUtils.clamp(u, 0, 1);
    const startEnv = MathUtils.smoothstep(Math.min(uc, 0.05) / 0.05, 0, 1);
    const endEnv = 1 - MathUtils.smoothstep(uc, 0.80, 1.0);
    const env = startEnv * endEnv;
    const p = macroSpline.getPoint(uc);
    const latExtra = 5.6 * evadeScale * fbmLat(uc * 21.0) + 0.88 * singerField.latAt(uc);
    const vertExtra = 4.2 * evadeScale * fbmVert(uc * 25.0) + 0.88 * singerField.vertAt(uc);
    p.addScaledVector(corridorRight, env * latExtra);
    p.addScaledVector(corridorUp, env * vertExtra);
    if (p.y < 10) p.y = 10 + 0.25 * (p.y - 10);
    return p;
  }

  function curveDerivatives(u) {
    const eps = 1.5e-4;
    const u0 = Math.max(0, u - eps);
    const u1 = Math.min(1, u + eps);
    const h = Math.max(1e-5, (u1 - u0) * 0.5);
    const pm = compositeCurveAt(u0);
    const p = compositeCurveAt(MathUtils.clamp(u, 0, 1));
    const pp = compositeCurveAt(u1);
    const d1 = new Vector3().subVectors(pp, pm).divideScalar(u1 - u0);
    const d2 = new Vector3().copy(pp).add(pm).addScaledVector(p, -2).divideScalar(h * h);
    const speedParam = Math.max(d1.length(), 1.0);
    // Geometric curvature kappa = ||d1 x d2|| / ||d1||^3 [1/m].
    const kappa = new Vector3().crossVectors(d1, d2).length() / (speedParam * speedParam * speedParam);
    return { d1, speedParam, kappa };
  }

  // Max normal acceleration ceiling so total load stays realistic (<= 6.2 G at default 3.2 G).
  const maxTgtNormalAcc = (1.45 + 1.02 * evadeG) * G;

  let uParam = 0;
  const tgtPos = compositeCurveAt(0);
  const initD = curveDerivatives(0);
  let curTgtSpeed = tgtSpeed;
  const tgtVel = initD.d1.clone().normalize().multiplyScalar(curTgtSpeed);
  const prevTgtVel = tgtVel.clone();

  // Interceptor initial conditions (launches from launchOrigin).
  const obsSpeed = rand(56, 64);
  const obsPos = launchOrigin.clone();
  const initLead = tgtPos.clone().addScaledVector(corridorDir, 40);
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
  let missTime = null;
  let closestRange = Infinity;
  let nextRecordTime = 0;
  let postContactEnd = MAX_DURATION;

  const maxObsAccel = 14.0 * G;
  const autopilotTau = 0.055; // 3-DoF 1st-order airframe/actuator lag [s]
  const attitudeTau6DoF = 0.02; // 6-DoF agile interceptor attitude lag [s]
  const thrustTau6DoF = 0.03;   // 6-DoF agile interceptor thrust lag [s]
  const maxRate6DoFDegSec = 1000;
  const oglParams = {
    ...DEFAULT_OGL_PARAMS,
    // Combine thrust lag (30 ms) + attitude lag (20 ms) in 6-DoF agile quad mode.
    autopilotTau: physicsMode === '6dof' ? (thrustTau6DoF + attitudeTau6DoF) : autopilotTau,
    singerTauM,
    fovHalfAngleRad: MathUtils.degToRad(fovHalfDeg),
  };
  const obsAccActual = new Vector3();
  const obsAccCue = new Vector3();
  const body6DoF = { qBody: null, thrust: G, omegaBody: new Vector3() };
  let curQBody = null;
  let curQCam = null;
  const curUCam = obsVel.clone().normalize();
  const curFDesUnit = new Vector3(0, 1, 0);
  const rlObs = new Float32Array(18);
  const rlOut = new Float32Array(3);
  const rlPrevU = new Vector3();
  const rlU = new Vector3();
  const rlPrevABase = new Vector3();
  const rlPrevOmegaLos = new Vector3();
  let rlPrevDist = obsPos.distanceTo(tgtPos);
  let rlPrevVc = obsSpeed + tgtSpeed;
  let rlPrevTGo = rlPrevDist / Math.max(rlPrevVc, 1.0);
  let lockStartTime = null;
  let peakCmdG = 0;
  const tgtAcc = new Vector3();
  const evadeModes = ['zigzag_3d', 'switchback_dive', 'corkscrew_weave'];
  const evadeMode = evadeModes[Math.floor(rng() * evadeModes.length)];

  const totalSteps = Math.floor(MAX_DURATION / SIM_DT);
  for (let step = 0; step <= totalSteps; step++) {
    const t = step * SIM_DT;

    // 1. OV5647 FOV & range check (nose apex stays pinned to body forward -Z; cone rotates to uCam in 6-DoF).
    const obsAxis = obsVel.clone().normalize();
    const bodyForward = (physicsMode === '6dof' && curQBody)
      ? new Vector3(0, 0, -1).applyQuaternion(curQBody).normalize()
      : obsAxis;
    const boresightAxis = physicsMode === '6dof' ? curUCam : obsAxis;
    const nose = obsPos.clone().addScaledVector(bodyForward, noseOffset);
    const toTarget = new Vector3().subVectors(tgtPos, nose);
    const trueRange = obsPos.distanceTo(tgtPos);
    const offBoresightDeg = MathUtils.radToDeg(boresightAxis.angleTo(toTarget));
    const inAngle = offBoresightDeg <= fovHalfDeg + 1e-6;
    const inRange = trueRange <= maxVisionRange;
    const insideFov = inAngle && inRange;
    const inCore = inAngle && offBoresightDeg <= 30 && inRange;
    if (inRange && !inAngle && contactTime === null) hadFovLoss = true;
    const seekerPhase = insideFov ? 'VISION LOCK (OV5647)' : 'SEARCHING / INS APPROACH';

    // 2a. Coarse mid-course cue update outside onboard vision range.
    if (!inRange && t + 1e-9 >= nextCueTime) {
      cuePos.copy(tgtPos);
      cueVel.copy(corridorDir).multiplyScalar(tgtSpeed * 0.52).addScaledVector(tgtVel, 0.48);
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
          else estTargetVel.lerp(rawVel, 0.45);

          const rawAcc = new Vector3().subVectors(estTargetVel, prevEstVel).divideScalar(dtEst);
          clampVecLength(rawAcc, 4.5 * G);
          estTargetAcc.lerp(rawAcc, 0.22);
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
    let propagatedTarget = null;
    if (estTargetPos) {
      const age = Math.min(0.25, Math.max(0, t - lastDetectionCaptureTime));
      propagatedTarget = propagateTargetState(estTargetPos, estTargetVel, estTargetAcc, age, 0.25);
      predictedPos = propagatedTarget.pos;
    }

    // 4. Two-phase interceptor guidance with smooth handover & 1st-order autopilot lag.
    const obsAccCmd = new Vector3();
    let losRate = null;
    let closing = 0;

    if (contactTime === null && missTime === null) {
      // Mid-course lead-intercept PNG (keeps interceptor on collision triangle before 35 m vision lock).
      const cueAge = Math.min(0.5, Math.max(0, t - cueTime));
      const cuePred = cuePos.clone().addScaledVector(cueVel, cueAge);
      const rCue = new Vector3().subVectors(cuePred, obsPos);
      const distCue = Math.max(rCue.length(), 1.0);
      const uCue = rCue.clone().divideScalar(distCue);
      const vRelCue = new Vector3().subVectors(cueVel, obsVel);
      const closingCue = -vRelCue.dot(uCue);
      const omegaCue = new Vector3().crossVectors(rCue, vRelCue).divideScalar(distCue * distCue);
      const vCloseCue = Math.max(closingCue, obsSpeed * 0.72);
      const perpCue = uCue.clone().addScaledVector(obsAxis, -uCue.dot(obsAxis));
      obsAccCue.copy(new Vector3().crossVectors(omegaCue, obsAxis).multiplyScalar(4.2 * vCloseCue))
        .addScaledVector(perpCue, 14.0);
      obsAccCue.addScaledVector(obsAxis, -obsAccCue.dot(obsAxis));
      clampVecLength(obsAccCue, maxObsAccel * 0.85);

      // Keep short terminal coasting on propagated state during brief <= 12m crossing excursions.
      const coastActive = !insideFov && predictedPos !== null
        && trueRange <= 12.0 && lastDetectionCaptureTime !== null
        && (t - lastDetectionCaptureTime) <= 0.25;

      if ((insideFov || coastActive) && predictedPos) {
        if (lockStartTime === null) lockStartTime = t;
        const rVec = new Vector3().subVectors(predictedPos, obsPos);
        const dist = Math.max(rVec.length(), 0.25);
        const uR = rVec.clone().divideScalar(dist);
        const vRel = new Vector3().subVectors(estTargetVel, obsVel);
        closing = -vRel.dot(uR);
        const omegaLos = new Vector3().crossVectors(rVec, vRel).divideScalar(dist * dist);
        losRate = omegaLos.length();

        const vClosingEff = Math.max(closing, obsSpeed * 0.75);
        const perpErr = uR.clone().addScaledVector(obsAxis, -uR.dot(obsAxis));

        // Smooth 0.20 s blend from mid-course cue to terminal vision guidance.
        const blend = MathUtils.smoothstep((t - lockStartTime) / 0.20, 0, 1);

        if (guidanceLaw === 'ogl_singer_fov' || guidanceLaw === 'ogl_singer_fov_rl') {
          const oglRes = computeOglSingerFovAccel({
            selfPos: obsPos,
            selfVel: obsVel,
            targetPos: propagatedTarget.pos,
            targetVel: propagatedTarget.vel,
            targetAccel: propagatedTarget.accel,
            selfAccel: obsAccActual,
            selfBoresight: boresightAxis,
            navConstant,
            maxAccel: maxObsAccel,
            minEffectiveRange: 0.25,
          }, oglParams, false);
          closing = oglRes.vClosing;
          losRate = oglRes.omegaLos.length();
          obsAccCmd.copy(oglRes.aCmd);
          obsAccCmd.lerp(obsAccCue, 1 - blend);
          obsAccCmd.addScaledVector(obsAxis, -obsAccCmd.dot(obsAxis));

          if (guidanceLaw === 'ogl_singer_fov_rl') {
            if (step % 4 === 0) {
              const qInv = curQBody ? curQBody.clone().invert() : new Quaternion();
              const yBodyW = curQBody ? new Vector3(0, 1, 0).applyQuaternion(curQBody) : new Vector3(0, 1, 0);
              const eAttB = curFDesUnit.clone().sub(yBodyW).applyQuaternion(qInv);
              const omegaMax = MathUtils.degToRad(500);
              const omB = body6DoF.omegaBody;
              const omLosB = rlPrevOmegaLos.clone().applyQuaternion(qInv);
              const aBaseB = rlPrevABase.clone().applyQuaternion(qInv);
              const daPrevB = rlPrevU.clone().multiplyScalar(RESIDUAL_MAX_ACCEL_MPS2).applyQuaternion(qInv);
              rlObs[0] = eAttB.x; rlObs[1] = eAttB.y; rlObs[2] = eAttB.z;
              rlObs[3] = MathUtils.clamp(omB.x / omegaMax, -2, 2);
              rlObs[4] = MathUtils.clamp(omB.y / omegaMax, -2, 2);
              rlObs[5] = MathUtils.clamp(omB.z / omegaMax, -2, 2);
              rlObs[6] = MathUtils.clamp(rlPrevDist / 35.0, 0, 8);
              rlObs[7] = MathUtils.clamp(rlPrevVc / 100.0, -1, 2);
              rlObs[8] = MathUtils.clamp(omLosB.x / 4.0, -3, 3);
              rlObs[9] = MathUtils.clamp(omLosB.y / 4.0, -3, 3);
              rlObs[10] = MathUtils.clamp(omLosB.z / 4.0, -3, 3);
              rlObs[11] = MathUtils.clamp(rlPrevTGo / 1.5, 0, 2);
              rlObs[12] = MathUtils.clamp(aBaseB.x / maxObsAccel, -1.5, 1.5);
              rlObs[13] = MathUtils.clamp(aBaseB.y / maxObsAccel, -1.5, 1.5);
              rlObs[14] = MathUtils.clamp(aBaseB.z / maxObsAccel, -1.5, 1.5);
              rlObs[15] = MathUtils.clamp(daPrevB.x / maxObsAccel, -1, 1);
              rlObs[16] = MathUtils.clamp(daPrevB.y / maxObsAccel, -1, 1);
              rlObs[17] = MathUtils.clamp(daPrevB.z / maxObsAccel, -1, 1);
              residualMlpForward(rlObs, rlOut);
              rlU.set(rlOut[0], rlOut[1], rlOut[2]);
              rlPrevU.copy(rlU);
            }
            if (curQBody && rlU.lengthSq() > 0) {
              const daW = rlU.clone().multiplyScalar(RESIDUAL_MAX_ACCEL_MPS2).applyQuaternion(curQBody);
              daW.addScaledVector(obsAxis, -daW.dot(obsAxis));
              obsAccCmd.add(daW);
            }
          }
          rlPrevABase.copy(obsAccCmd);
          rlPrevOmegaLos.copy(oglRes.omegaLos);
          rlPrevDist = trueRange;
          rlPrevVc = oglRes.vClosing;
          rlPrevTGo = oglRes.tGo;

          // Apply KKT FOV barrier AFTER handover blend and residual add, immediately BEFORE final clip.
          obsAccCmd.copy(applyFovBarrier(obsAccCmd, oglRes.uR, oglRes.uCam, maxObsAccel, oglParams));
        } else {
          if (guidanceLaw === 'pp') {
            obsAccCmd.copy(perpErr).multiplyScalar(navConstant * obsSpeed * 0.65);
          } else if (guidanceLaw === 'png') {
            obsAccCmd.copy(new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(navConstant * vClosingEff));
          } else {
            // Pure 3D Augmented PNG + small boresight hold term.
            const aPng = new Vector3().crossVectors(omegaLos, obsAxis).multiplyScalar(navConstant * vClosingEff);
            const aTgtPerp = estTargetAcc.clone().addScaledVector(uR, -estTargetAcc.dot(uR));
            obsAccCmd.copy(aPng)
              .addScaledVector(aTgtPerp, 0.5 * navConstant)
              .addScaledVector(perpErr, 12.0);
          }
          obsAccCmd.lerp(obsAccCue, 1 - blend);
          obsAccCmd.addScaledVector(obsAxis, -obsAccCmd.dot(obsAxis));
          clampVecLength(obsAccCmd, maxObsAccel);
        }
      } else {
        lockStartTime = null;
        closing = closingCue;
        obsAccCmd.copy(obsAccCue);
        rlPrevABase.copy(obsAccCue);
        rlPrevOmegaLos.copy(omegaCue);
        rlPrevDist = trueRange;
        rlPrevVc = closingCue;
        rlPrevTGo = trueRange / Math.max(closingCue, 1.0);
        if (step % 4 === 0) { rlU.set(0, 0, 0); rlPrevU.set(0, 0, 0); }
      }
      peakCmdG = Math.max(peakCmdG, obsAccCmd.length() / G);
      if (physicsMode === '6dof') {
        const res6 = stepInterceptor6DoF(body6DoF, obsAccCmd, obsVel, SIM_DT, {
          camTiltDeg,
          attitudeTau: attitudeTau6DoF,
          thrustTau: thrustTau6DoF,
          maxRateDegSec: maxRate6DoFDegSec,
          maxAccel: maxObsAccel,
        });
        curQBody = res6.qBody;
        curQCam = res6.qCam;
        curUCam.copy(res6.uCam);
        curFDesUnit.copy(res6.fDesUnit);
        obsAccActual.copy(res6.aActual);
      } else {
        // 1st-order airframe/actuator response lag prevents instant step-snaps.
        const lagAlpha = 1 - Math.exp(-SIM_DT / autopilotTau);
        obsAccActual.lerp(obsAccCmd, lagAlpha);
        clampVecLength(obsAccActual, maxObsAccel);
        curUCam.copy(obsAxis);
      }
    } else {
      obsAccActual.multiplyScalar(Math.exp(-SIM_DT / 0.25));
    }

    const evading = contactTime === null && missTime === null;

    // 5. Record 60 Hz playback frame.
    if (t + 1e-9 >= nextRecordTime) {
      const obsLoadVec = obsAccActual.clone().add(new Vector3(0, G, 0));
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
        obsQuaternion: curQBody ? curQBody.clone() : null,
        camQuaternion: curQCam ? curQCam.clone() : null,
        boresightVec: curUCam.clone(),
        confirmed: contactTime !== null,
        missed: missTime !== null,
      });
      nextRecordTime += RECORD_DT;
    }

    if (t >= postContactEnd) break;

    // 6. Advance target along exact 3-layer composite curve with FPV hairpin corner-braking (v <= sqrt(a_max / kappa)).
    const prevObs = obsPos.clone();
    const prevTgt = tgtPos.clone();

    if (contactTime === null && missTime === null) {
      const deriv = curveDerivatives(uParam);
      // Curvature-limited cornering speed: real FPV pilots brake into sharp hairpins so normal G stays <= maxTgtNormalAcc!
      const cornerCap = deriv.kappa > 1e-4 ? Math.sqrt(maxTgtNormalAcc / deriv.kappa) : tgtSpeed;
      const desiredSpd = MathUtils.clamp(Math.min(tgtSpeed, cornerCap), tgtSpeed * 0.48, tgtSpeed);
      // Smooth longitudinal throttle/braking lag (~1.8 G longitudinal authority).
      const maxDv = 2.0 * G * SIM_DT;
      curTgtSpeed += MathUtils.clamp(desiredSpd - curTgtSpeed, -maxDv, maxDv);

      const du1 = (curTgtSpeed * SIM_DT) / deriv.speedParam;
      const midDeriv = curveDerivatives(Math.min(1, uParam + 0.5 * du1));
      uParam = Math.min(1, uParam + (curTgtSpeed * SIM_DT) / midDeriv.speedParam);

      const nextPos = compositeCurveAt(uParam);
      prevTgtVel.copy(tgtVel);
      const stepVec = new Vector3().subVectors(nextPos, tgtPos);
      if (stepVec.lengthSq() > 1e-10) {
        tgtVel.copy(stepVec).divideScalar(SIM_DT);
      }
      tgtAcc.subVectors(tgtVel, prevTgtVel).divideScalar(SIM_DT);
      clampVecLength(tgtAcc, maxTgtNormalAcc * 1.12);
      tgtPos.copy(nextPos);

      obsVel.addScaledVector(obsAccActual, SIM_DT);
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
        postContactEnd = Math.min(MAX_DURATION, contactTime + 1.4);
      } else if (t + SIM_DT > 0.5 && closestRange <= 30.0 && stepClosest > closestRange + 1.5) {
        // First-pass miss: CPA passed without hitting within INTERCEPT_RADIUS.
        missTime = t + SIM_DT;
        postContactEnd = Math.min(MAX_DURATION, missTime + 1.0);
      }
    } else {
      obsPos.addScaledVector(obsVel, SIM_DT);
      tgtPos.addScaledVector(tgtVel, SIM_DT);
      tgtAcc.set(0, 0, 0);
    }
  }

  const finalDuration = frames.length > 0 ? frames[frames.length - 1].time : 1.0;
  const outcome = contactTime !== null ? 'HIT' : (hadFovLoss ? 'OUT_OF_FOV' : 'MISSED');
  // Reusable scratch sample avoids allocating 5 Vector3s + 1 object every animation frame.
  const sampleOut = {
    observer: new Vector3(),
    subject: new Vector3(),
    observerVelocity: new Vector3(),
    subjectVelocity: new Vector3(),
    nose: new Vector3(),
    closest: closestRange,
  };
  return {
    seed,
    evadeModel: 'spline+fbm+singer',
    switchIntervals,
    launchOrigin: launchOrigin.clone(),
    targetGoal: defendedPoint.clone(),
    curveEndpoint: compositeCurveAt(1.0),
    guidanceLaw,
    physicsMode,
    camTiltDeg,
    navConstant,
    singerTauM,
    fovDeg,
    maxVisionRange,
    evasionG: evadeG,
    evadeMode,
    tgtSpeed,
    obsSpeed,
    tgtAlt,
    contactTime,
    missTime,
    outcome,
    hadFovLoss,
    peakCmdG,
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
      sampleOut.time = t;
      sampleOut.observer.lerpVectors(f0.observer, f1.observer, a);
      sampleOut.subject.lerpVectors(f0.subject, f1.subject, a);
      sampleOut.observerVelocity.lerpVectors(f0.observerVelocity, f1.observerVelocity, a);
      sampleOut.subjectVelocity.lerpVectors(f0.subjectVelocity, f1.subjectVelocity, a);
      sampleOut.nose.lerpVectors(f0.nose, f1.nose, a);
      sampleOut.observerSpeed = MathUtils.lerp(f0.observerSpeed, f1.observerSpeed, a);
      sampleOut.subjectSpeed = MathUtils.lerp(f0.subjectSpeed, f1.subjectSpeed, a);
      sampleOut.observerLoadG = MathUtils.lerp(f0.observerLoadG, f1.observerLoadG, a);
      sampleOut.subjectLoadG = MathUtils.lerp(f0.subjectLoadG, f1.subjectLoadG, a);
      sampleOut.range = MathUtils.lerp(f0.range, f1.range, a);
      sampleOut.closing = MathUtils.lerp(f0.closing, f1.closing, a);
      sampleOut.losRate = f0.losRate;
      sampleOut.evading = f0.evading;
      sampleOut.evadeMode = f0.evadeMode;
      sampleOut.subjectSnapRate = f0.subjectSnapRate;
      sampleOut.detection = f0.detection;
      sampleOut.detectionAgeMs = f0.detectionAgeMs;
      sampleOut.inside = f0.inside;
      sampleOut.inAngle = f0.inAngle;
      sampleOut.inRange = f0.inRange;
      sampleOut.inCore = f0.inCore;
      sampleOut.seekerPhase = f0.seekerPhase;
      sampleOut.angle = MathUtils.lerp(f0.angle, f1.angle, a);
      if (f0.obsQuaternion && f1.obsQuaternion) {
        sampleOut.obsQuaternion = (sampleOut.obsQuaternion || new Quaternion()).slerpQuaternions(f0.obsQuaternion, f1.obsQuaternion, a);
      } else {
        sampleOut.obsQuaternion = null;
      }
      if (f0.camQuaternion && f1.camQuaternion) {
        sampleOut.camQuaternion = (sampleOut.camQuaternion || new Quaternion()).slerpQuaternions(f0.camQuaternion, f1.camQuaternion, a);
      } else {
        sampleOut.camQuaternion = null;
      }
      sampleOut.confirmed = contactTime !== null && t >= contactTime;
      sampleOut.contactTime = contactTime;
      sampleOut.missed = missTime !== null && t >= missTime;
      sampleOut.missTime = missTime;
      return sampleOut;
    },
  };
}
