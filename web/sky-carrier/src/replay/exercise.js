import { CatmullRomCurve3, Vector3 } from 'three';

export const duration = 24;
const cueTime = 20;
export const launch = new Vector3(0, 0, 0);
const contact = new Vector3(0, 11, -44);
export const stagingCue = contact.clone();
const observer = new CatmullRomCurve3([
  launch.toArray(), [-2, 5, -9], [-6, 9, -18], [-4, 13, -27],
  [2, 12, -35], contact.toArray(), [-5, 14, -54],
].map((point) => new Vector3(...point)));

// The scripted target weaves across the approach and changes altitude.
// Keep the distance to the fixed launch point independent of those offsets.
const offsets = new CatmullRomCurve3([
  [1, 13], [16, 21], [-12, 16], [-18, 9], [10, 17], [0, 11], [-9, 7],
].map(([x, y]) => new Vector3(x, y, 0)));
function inboundTarget(time, at) {
  const offset = offsets.getPoint(at);
  const radius = contact.distanceTo(launch) + (cueTime - time) * 2.65;
  offset.z = -Math.sqrt(radius * radius - offset.x * offset.x - offset.y * offset.y);
  return offset.add(launch);
}

function progress(time) {
  if (time <= cueTime) return Math.max(0, time) / cueTime * 5 / 6;
  return Math.min(1, 5 / 6 + (time - cueTime) / (duration - cueTime) / 6);
}

export function positions(time) {
  const t = Math.min(duration, Math.max(0, time));
  const at = progress(t);
  return { observer: observer.getPoint(at), subject: inboundTarget(t, at) };
}

function rangeAt(time) {
  const sample = positions(time);
  return sample.observer.distanceTo(sample.subject);
}

const threshold = 2.5;
const sampleTimes = Array.from({ length: duration * 60 + 1 }, (_, index) => index / 60);
export const contactTime = sampleTimes.find((time) => rangeAt(time) < threshold);
const closest = sampleTimes.reduce((best, time) => Math.min(best, rangeAt(time)), Infinity);

export function exerciseFrame(time) {
  const sample = positions(time);
  const tPrev = Math.max(0, time - 0.05);
  const tNext = Math.min(duration, time + 0.05);
  const previous = positions(tPrev);
  const following = positions(tNext);
  const dt = Math.max(tNext - tPrev, 1e-4);
  const los = sample.subject.clone().sub(sample.observer);
  const previousLos = previous.subject.clone().sub(previous.observer);
  const followingLos = following.subject.clone().sub(following.observer);
  const range = los.length();

  const obsVel = following.observer.clone().sub(previous.observer).divideScalar(dt);
  const subVel = following.subject.clone().sub(previous.subject).divideScalar(dt);

  // Finite-difference acceleration for realistic Load (G) telemetry.
  const dtHalf = Math.max(0.05, 0.05);
  const pPrev2 = positions(Math.max(0, tPrev - dtHalf));
  const pNext2 = positions(Math.min(duration, tNext + dtHalf));
  const obsV1 = sample.observer.clone().sub(pPrev2.observer).divideScalar(Math.max(time - Math.max(0, tPrev - dtHalf), 1e-4));
  const obsV2 = pNext2.observer.clone().sub(sample.observer).divideScalar(Math.max(Math.min(duration, tNext + dtHalf) - time, 1e-4));
  const obsAcc = obsV2.sub(obsV1).divideScalar(Math.max(dt, 1e-4));
  obsAcc.y += 9.81;

  const subV1 = sample.subject.clone().sub(pPrev2.subject).divideScalar(Math.max(time - Math.max(0, tPrev - dtHalf), 1e-4));
  const subV2 = pNext2.subject.clone().sub(sample.subject).divideScalar(Math.max(Math.min(duration, tNext + dtHalf) - time, 1e-4));
  const subAcc = subV2.sub(subV1).divideScalar(Math.max(dt, 1e-4));
  subAcc.y += 9.81;

  return {
    ...sample, range, closest,
    closing: (previousLos.length() - followingLos.length()) / dt,
    losRate: range > threshold ? previousLos.angleTo(followingLos) / dt : null,
    observerVelocity: obsVel,
    subjectVelocity: subVel,
    observerSpeed: obsVel.length(),
    subjectSpeed: subVel.length(),
    observerLoadG: obsAcc.length() / 9.81,
    subjectLoadG: subAcc.length() / 9.81,
    confirmed: time >= contactTime,
    time,
  };
}
