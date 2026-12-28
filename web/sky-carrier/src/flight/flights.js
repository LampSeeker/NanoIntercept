import { Matrix4, Quaternion, Vector3 } from 'three';
import { smooth } from './ground.js';

export const DURATION = 240;
export const HZ = 20;
const COUNT = DURATION * HZ + 1;
const PAD = 3 * HZ; // extra samples on both ends for smoothing
const STEP = 4;
const G = 9.80665;

// Each leg continues from the previous one: go (m), turn (deg, right positive), loop (radius), dy (m climbed).
const LEAD = {
  start: [-6000, 520, 1500], heading: 0, speed: 165, energy: .5,
  legs: [
    { go: 4500, dy: -200 }, { go: 1500 },
    { mark: '공중제비', loop: 600 }, { go: 2000 },
    { turn: -180, r: 1100, dy: 300 }, { go: 3500 },
    { mark: '360° 선회', turn: 360, r: 900 }, { go: 1500 },
    { turn: -180, r: 1100, dy: -200 }, { go: 1200 },
    { mark: '편대 산개', go: 1800, dy: 150 }, { loop: 700 }, { go: 1500 },
    { mark: '재집결', go: 2000 }, { turn: -180, r: 1200 }, { go: 9000 },
  ],
};

export const FLIGHTS = [
  { id: 'aero1', name: '에어로팀 1', model: 'jet', color: '#ff3b2f', path: LEAD },
  { id: 'aero2', name: '에어로팀 2', model: 'jet', color: '#ff8a1f', wing: [-20, -2, 17] },
  { id: 'aero3', name: '에어로팀 3', model: 'jet', color: '#ffd02e', wing: [20, -2, 17] },
  { id: 'aero4', name: '에어로팀 4', model: 'jet', color: '#ff5c8a', wing: [0, -5, 36] },
  { id: 'airliner', name: '여객기', model: 'airliner', color: '#e8f1ff', path: {
    start: [-18000, 3400, -6000], heading: 0, speed: 205,
    legs: [{ go: 14000 }, { turn: 120, r: 12000 }, { go: 14000 }],
  } },
  { id: 'light', name: '경비행기', model: 'light', color: '#49b6ff', path: {
    start: [-3500, 380, -2500], heading: 0, speed: 55,
    legs: [{ go: 3000, dy: 60 }, { turn: 90, r: 500 }, { go: 1200 }, { turn: 90, r: 500 }, { go: 3200, dy: -80 },
      { turn: 90, r: 500 }, { go: 1200 }, { turn: 90, r: 500 }, { go: 6000, dy: 90 }],
  } },
  { id: 'glider', name: '글라이더', model: 'glider', color: '#6df08a', path: {
    start: [2600, 480, 2900], heading: 40, speed: 29,
    legs: [{ turn: 360 * 7, r: 180, dy: 700 }],
  } },
];

function trace({ start, heading, legs }) {
  let [x, y, z] = start, yaw = heading * Math.PI / 180;
  const points = [[x, y, z]], marks = [];
  for (const leg of legs) {
    if (leg.mark) marks.push({ name: leg.mark, at: (points.length - 1) * STEP });
    const angle = (leg.turn ?? 0) * Math.PI / 180;
    const length = leg.loop ? 2 * Math.PI * leg.loop : leg.go ?? Math.abs(angle) * leg.r;
    const steps = Math.round(length / STEP), base = y;
    for (let i = 1; i <= steps; i++) {
      const pitch = leg.loop ? 2 * Math.PI * (i - .5) / steps : 0;
      yaw += angle / steps;
      x += Math.cos(yaw) * Math.cos(pitch) * STEP;
      z += Math.sin(yaw) * Math.cos(pitch) * STEP;
      y = leg.loop ? y + Math.sin(pitch) * STEP : base + (leg.dy ?? 0) * smooth(0, 1, i / steps);
      points.push([x, y, z]);
    }
  }
  return { points, marks };
}

function fly(path) {
  const { points, marks } = trace(path);
  const raw = [], events = [];
  let s = 0;
  for (let i = 0; i < COUNT + 2 * PAD; i++) {
    const k = Math.floor(s / STEP);
    if (k + 1 >= points.length) throw new Error('Flight path is shorter than the replay');
    const a = points[k], b = points[k + 1], f = s / STEP - k;
    const p = a.map((v, axis) => v + (b[axis] - v) * f);
    raw.push(p);
    while (marks.length && marks[0].at <= s) events.push({ name: marks.shift().name, t: Math.max(0, (i - PAD) / HZ) });
    // Trade part of the speed for height so that loops slow down at the top.
    s += Math.sqrt(path.speed ** 2 - 2 * G * (path.energy ?? 0) * (p[1] - path.start[1])) / HZ;
  }
  return { raw, events: events.filter((e) => e.t < DURATION) };
}

export const createTrack = () => ({
  position: new Float32Array(COUNT * 3), rotation: new Float32Array(COUNT * 4),
  speed: new Float32Array(COUNT), climb: new Float32Array(COUNT),
  load: new Float32Array(COUNT), distance: new Float32Array(COUNT),
  last: COUNT - 1,
});

export function record(track, i, state) {
  state.position.toArray(track.position, i * 3);
  state.rotation.toArray(track.rotation, i * 4);
  for (const key of ['speed', 'climb', 'load', 'distance']) track[key][i] = state[key];
  track.last = i;
}

// Turns positions into a full track: coordinated flight fixes the bank angle and load factor.
function finish(raw) {
  for (let pass = 0, r = HZ / 2; pass < 3; pass++) {
    raw = raw.map((p, i) => {
      const w = Math.min(r, i, raw.length - 1 - i);
      const sum = [0, 0, 0];
      for (let j = i - w; j <= i + w; j++) for (let k = 0; k < 3; k++) sum[k] += raw[j][k];
      return sum.map((v) => v / (2 * w + 1));
    });
  }
  const track = createTrack();
  const v = new Vector3(), lift = new Vector3(), up = new Vector3(0, 1, 0), right = new Vector3();
  const basis = new Matrix4(), q = new Quaternion();
  for (let i = 0; i < COUNT; i++) {
    const n = i + PAD, a = raw[n - 1], b = raw[n], c = raw[n + 1];
    v.set(c[0] - a[0], c[1] - a[1], c[2] - a[2]).multiplyScalar(HZ / 2);
    lift.set(c[0] - 2*b[0] + a[0], c[1] - 2*b[1] + a[1], c[2] - 2*b[2] + a[2]).multiplyScalar(HZ * HZ);
    lift.y += G;
    track.speed[i] = v.length();
    track.climb[i] = v.y;
    track.distance[i] = i && track.distance[i - 1] + track.speed[i] / HZ;
    v.normalize();
    lift.addScaledVector(v, -lift.dot(v)).divideScalar(G);
    up.addScaledVector(lift, .2);
    up.addScaledVector(v, -up.dot(v)).normalize();
    track.load[i] = lift.dot(up);
    right.crossVectors(v, up);
    q.setFromRotationMatrix(basis.makeBasis(right, up, v.negate()));
    track.position.set(b, i * 3);
    q.toArray(track.rotation, i * 4);
  }
  return track;
}

export function buildFlights() {
  const lead = fly(LEAD), leadTrack = finish(lead.raw);
  const time = (name) => lead.events.find((e) => e.name === name).t;
  const out = time('편대 산개'), back = time('재집결');
  const q = new Quaternion(), offset = new Vector3();
  const flights = FLIGHTS.map((flight) => {
    if (flight.path === LEAD) return { ...flight, track: leadTrack };
    if (flight.path) return { ...flight, track: finish(fly(flight.path).raw) };
    const raw = lead.raw.map((p, n) => {
      const i = Math.min(COUNT - 1, Math.max(0, n - PAD)), t = i / HZ;
      const spread = 1 + 6 * smooth(out, out + 9, t) * (1 - smooth(back, back + 12, t));
      offset.fromArray(flight.wing).multiplyScalar(spread).applyQuaternion(q.fromArray(leadTrack.rotation, i * 4));
      return [p[0] + offset.x, p[1] + offset.y, p[2] + offset.z];
    });
    return { ...flight, track: finish(raw) };
  });
  return { flights, events: lead.events };
}

const next = new Vector3(), nextQ = new Quaternion();
export const createState = () => ({ position: new Vector3(), rotation: new Quaternion() });
export function sample(track, t, state) {
  const at = Math.min(track.last, Math.max(0, t * HZ)), i = Math.min(track.last - 1, Math.floor(at)), f = at - i;
  state.position.fromArray(track.position, i * 3).lerp(next.fromArray(track.position, i * 3 + 3), f);
  state.rotation.fromArray(track.rotation, i * 4).slerp(nextQ.fromArray(track.rotation, i * 4 + 4), f);
  for (const key of ['speed', 'climb', 'load', 'distance']) state[key] = track[key][i] + (track[key][i + 1] - track[key][i]) * f;
  // Speed of sound in the standard atmosphere.
  state.mach = state.speed / (20.047 * Math.sqrt(288.15 - .0065 * state.position.y));
  return state;
}
