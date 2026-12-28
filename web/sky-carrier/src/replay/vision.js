import { MathUtils, Vector3 } from 'three';
import { duration, exerciseFrame } from './exercise.js';

export const halfAngle = 80;
export const noseOffset = 3.02;
export const defaults = { fps: 30, latency: 33 };

export function readTiming(data) {
  // The synthetic bench frame timestamps describe tracking, not camera throughput.
  const metrics = data.inference ?? data.metrics ?? data;
  const fps = metrics.fps ?? metrics.inferenceFps ?? metrics.inference_fps ?? data.inferenceFps;
  const latency = metrics.latencyMs ?? metrics.latency_ms ?? metrics.inferenceLatencyMs ?? data.latencyMs;
  const hasRate = Number.isFinite(fps) && fps >= 1 && fps <= 120;
  const hasDelay = Number.isFinite(latency) && latency >= 0 && latency <= 500;
  return {
    fps: hasRate ? fps : defaults.fps, latency: hasDelay ? latency : defaults.latency,
    source: hasRate && hasDelay ? 'FILE' : hasRate || hasDelay ? 'MIXED' : 'SIM',
  };
}

export function sight(frame) {
  const axis = frame.observerVelocity.clone().normalize();
  const nose = frame.observer.clone().addScaledVector(axis, noseOffset);
  const angle = MathUtils.radToDeg(axis.angleTo(new Vector3().subVectors(frame.subject, nose)));
  return { nose, angle, inside: angle <= halfAngle + 1e-9 };
}

// Sample in replay seconds. A frame captured at n/fps appears at n/fps + latency.
export function exposureTime(t, { fps, latency }) {
  const tick = Math.floor((t - latency / 1000) * fps + 1e-9);
  return tick < 0 ? null : tick / fps;
}

export function createVisionClock() {
  let cachedTime;
  let capture;
  return (frame, time, length, timing) => {
    const current = sight(frame);
    const at = exposureTime(time, timing);
    const sampleTime = at === null ? null : at / length * duration;
    if (sampleTime !== cachedTime) {
      cachedTime = sampleTime;
      capture = sampleTime === null ? null : exerciseFrame(sampleTime);
      if (capture && !sight(capture).inside) capture = null;
    }
    const detection = current.inside && capture ? capture.subject : null;
    return {
      ...current, detection, at, age: detection ? (time - at) * 1000 : null,
      offset: detection ? detection.distanceTo(frame.subject) : null,
      state: !current.inside ? 'COAST' : detection ? 'LOCKED' : 'SEARCH',
    };
  };
}

