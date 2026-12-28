import { Quaternion, Vector3 } from 'three';
import { heightAt, onRunway, RUNWAY_HEIGHT } from './ground.js';

// iFlight Nazgul Evoque F5 V2 (6S) motors and frame at a chosen 1.3 kg. Sources and assumptions: see "FPV 드론" in the README.
const MASS = 1.3;                        // kg all up, chosen for this simulation (the stock drone is .695)
const ARM = .223 / 2 / Math.SQRT2;       // m, from the 223 mm wheelbase, iFlight
const PULL = [[.5, 564], [.6, 785], [.7, 1047], [.8, 1248], [.9, 1452], [1, 1678]]; // g per motor, iFlight test table
const AMPS = 7.02;                       // per motor at 564 g, same table; current grows with thrust^1.5
const BATTERY = 1.48 * 3600;             // ampere-seconds, 1480 mAh pack
const INERTIA = new Vector3(2.1e-3, 4.3e-3, 2.5e-3).multiplyScalar(MASS / .768); // pitch, yaw, roll: arXiv 2202.10796, scaled by mass
const LINEAR_DRAG = new Vector3(.3, .15, .3); // N per m/s: arXiv 2202.10796
const TORQUE = 1.909e-8 / 1.563e-6;      // propeller drag torque per newton of thrust: arXiv 2202.10796
const LAG = .0391;                       // s, motor time constant: arXiv 2307.06100
const NO_THRUST = 70;                    // m/s, axial speed where a full-speed propeller stops pulling (from pitch and rpm, estimated)
const BODY_DRAG = .028;                  // N per (m/s)^2, tuned to a top speed near 110 km/h
const G = 9.80665, GRAM = G / 1000, FULL = 1678 * GRAM, RAD = Math.PI / 180;
const RATES = new Vector3(360, 200, 360).multiplyScalar(RAD); // a key is always full stick, so stay below Betaflight's 670 deg/s
const SUBSTEPS = 4, DT = 1 / 120 / SUBSTEPS;
const clamp = (v, low, high) => Math.max(low, Math.min(high, v));

// Newtons per motor at rest. The table starts at 50%, and the same power law carries it down to zero.
export function pull(throttle) {
  if (throttle <= .5) return 564 * GRAM * (throttle * 2) ** Math.log2(1678 / 564);
  const i = Math.min(PULL.length - 2, Math.floor((throttle - .5) * 10 + 1e-9)), [a, low] = PULL[i], [, high] = PULL[i + 1];
  return (low + (high - low) * (throttle - a) * 10) * GRAM;
}
export const HOVER = .5 * (MASS / 4 / .564) ** (1 / Math.log2(1678 / 564));

const MOTORS = [[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([x, z]) => ({ x: x * ARM, z: z * ARM, spin: x * z }));

export function createDrone() {
  const state = { position: new Vector3(), velocity: new Vector3(), rotation: new Quaternion() };
  const spin = new Vector3(), stick = new Vector3(), torque = new Vector3(), force = new Vector3();
  const local = new Vector3(), momentum = new Vector3(), up = new Vector3(), back = new Quaternion(), turn = new Quaternion();
  const rotor = [0, 0, 0, 0], mix = [0, 0, 0, 0];

  function reset({ position, heading }) {
    state.position.fromArray(position);
    state.velocity.set(0, 0, 0);
    state.rotation.setFromAxisAngle(up.set(0, 1, 0), -heading * RAD);
    spin.set(0, 0, 0);
    stick.set(0, 0, 0);
    rotor.fill(Math.sqrt(MASS * G / 4 / FULL));
    Object.assign(state, { throttle: HOVER, distance: 0, speed: 0, climb: 0, load: 1, mach: 0, thrust: MASS * G, drag: 0, height: 0, charge: 1, crashed: false });
  }

  function substep(input) {
    // Acro mode: keys set a rotation rate, and nothing levels the drone when they are released.
    // The rate builds up while a key is held, so a short tap makes a small correction.
    local.set(input.pitch, -input.yaw, -input.roll);
    for (const axis of ['x', 'y', 'z']) stick[axis] += (local[axis] - stick[axis]) * DT * (local[axis] ? 3 : 14);
    torque.copy(stick).multiply(RATES).sub(spin).multiplyScalar(18).multiply(INERTIA);

    for (let i = 0; i < 4; i++) {
      const m = MOTORS[i];
      mix[i] = (-m.z * torque.x + m.x * torque.z) / (4 * ARM * ARM) + clamp(m.spin * torque.y / (4 * TORQUE), -2, 2);
    }
    // Keep the attitude command and give way on total thrust when a motor would saturate.
    const low = Math.min(...mix), high = Math.max(...mix), scale = Math.min(1, FULL / (high - low || 1));
    const base = clamp(pull(state.throttle), .02 * FULL - low * scale, Math.max(.02 * FULL - low * scale, FULL - high * scale));

    back.copy(state.rotation).invert();
    local.copy(state.velocity).applyQuaternion(back);
    torque.set(0, 0, 0);
    let thrust = 0, amps = 0;
    for (let i = 0; i < 4; i++) {
      const m = MOTORS[i], wanted = Math.sqrt(state.charge > 0 ? clamp(base + mix[i] * scale, 0, FULL) / FULL : 0);
      rotor[i] += (wanted - rotor[i]) * DT / LAG;
      amps += AMPS * (FULL * rotor[i] ** 2 / (564 * GRAM)) ** 1.5;
      const f = FULL * rotor[i] ** 2 * clamp(1 - local.y / (NO_THRUST * Math.max(rotor[i], .05)), 0, 1.3);
      thrust += f;
      torque.x -= m.z * f;
      torque.z += m.x * f;
      torque.y += m.spin * TORQUE * f;
    }

    state.charge = Math.max(0, state.charge - amps * DT / BATTERY);

    const speed = local.length();
    force.copy(local).multiply(LINEAR_DRAG).addScaledVector(local, BODY_DRAG * speed).negate();
    state.drag = force.length();
    state.thrust = thrust;
    force.y += thrust;
    state.load = force.y / (MASS * G);
    state.velocity.addScaledVector(force.applyQuaternion(state.rotation), DT / MASS);
    state.velocity.y -= G * DT;
    state.position.addScaledVector(state.velocity, DT);

    momentum.copy(spin).multiply(INERTIA);
    torque.sub(local.crossVectors(spin, momentum));
    spin.addScaledVector(torque.divide(INERTIA), DT);
    const angle = spin.length() * DT;
    if (angle > 1e-9) state.rotation.multiply(turn.setFromAxisAngle(local.copy(spin).normalize(), angle)).normalize();
  }

  function step(input) {
    state.throttle = clamp(state.throttle + input.throttle * .4 / 120, 0, 1);
    for (let i = 0; i < SUBSTEPS; i++) substep(input);
    const p = state.position, v = state.velocity;
    const ground = heightAt(p.x, p.z) + (onRunway(p.x, p.z) ? RUNWAY_HEIGHT : 0) + .05;
    if (p.y < ground) {
      up.set(0, 1, 0).applyQuaternion(state.rotation);
      state.crashed = v.length() > 5 || up.y < .7;
      p.y = ground; // a gentle touch rests on the ground
      v.set(v.x * .9, Math.max(0, v.y), v.z * .9);
      spin.multiplyScalar(.8);
    }
    state.speed = v.length();
    state.climb = v.y;
    state.mach = state.speed / 340;
    state.height = p.y - ground;
    state.distance += state.speed / 120;
  }

  const readout = () => `스로틀 ${(state.throttle * 100).toFixed(0)}%   속도 ${(state.speed * 3.6).toFixed(0)} km/h   지면에서 ${state.height.toFixed(0)} m   배터리 ${(state.charge * 100).toFixed(0)}%   추력 ${state.thrust.toFixed(0)} N   항력 ${state.drag.toFixed(1)} N`;
  return { state, reset, step, readout };
}
