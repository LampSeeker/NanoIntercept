import test from 'node:test';
import assert from 'node:assert/strict';
import { Vector3 } from 'three';
import { createFov } from '../src/replay/environment.js';
import { contactTime, duration, exerciseFrame, launch, positions } from '../src/replay/exercise.js';
import { createVisionClock, defaults, exposureTime, noseOffset, readTiming, sight } from '../src/replay/vision.js';

test('bench sample cadence is independent from camera metadata', () => {
  assert.deepEqual(readTiming({ frames: [{ t: 0 }, { t: .05 }] }), { fps: 30, latency: 33, source: 'SIM' });
  assert.deepEqual(readTiming({ inference: { fps: 29.97, latencyMs: 42 } }), { fps: 29.97, latency: 42, source: 'FILE' });
  assert.deepEqual(readTiming({ metrics: { inferenceFps: 0, latencyMs: 0 } }), { fps: 30, latency: 0, source: 'MIXED' });
  assert.deepEqual(readTiming({ inferenceFps: NaN, latencyMs: -8 }), { fps: 30, latency: 33, source: 'SIM' });
});

test('160 degree cone matches the inclusive 80 degree display boundary', () => {
  const cone = createFov().group.children[0].geometry;
  const { radius, height } = cone.parameters;
  assert.ok(Math.abs(Math.atan2(radius, height)*180/Math.PI - 80) < 1e-8);
  cone.computeBoundingBox();
  assert.ok(Math.abs(cone.boundingBox.max.z) < 1e-6);
  const frame = { observer: new Vector3(), observerVelocity: new Vector3(0, 0, -5) };
  for (const degrees of [0, 79.999, 80, 80.001, 90, 180]) {
    const rad = degrees*Math.PI/180;
    const subject = new Vector3(Math.sin(rad), 0, -noseOffset-Math.cos(rad));
    assert.equal(sight({ ...frame, subject }).inside, degrees <= 80);
  }
});

test('the box holds a captured position until the next sample arrives', () => {
  assert.equal(exposureTime(.0329, defaults), null);
  assert.equal(exposureTime(.033, defaults), 0);
  assert.equal(exposureTime(.033 + 1/30, defaults), 1/30);
  const vision = createVisionClock();
  const sample = (t) => vision(exerciseFrame(t), t, duration, defaults);
  assert.equal(sample(0).state, 'SEARCH');
  const before = sample(1.034);
  const after = sample(1.065);
  assert.equal(before.at, 1);
  assert.equal(before.detection, after.detection);
  assert.notEqual(before.offset, after.offset);
  assert.notDeepEqual(sample(1.067).detection, before.detection);
  assert.equal(sample(19.7).state, 'COAST');
  assert.equal(sample(20).detection, null);
  assert.equal(sample(1.034).state, 'LOCKED');
  assert.deepEqual(sample(1.034).detection, before.detection);
});

test('a replay with another duration still samples in replay seconds', () => {
  const vision = createVisionClock();
  const sample = vision(exerciseFrame(4.44), 2.22, 12, { fps: 10, latency: 200 });
  assert.equal(sample.at, 2);
  assert.deepEqual(sample.detection, exerciseFrame(4).subject);
  assert.ok(Math.abs(sample.age - 220) < 1e-6);
});

test('the default flight starts at center and the weaving target stays inbound', () => {
  assert.deepEqual(positions(0).observer.toArray(), [0, 0, 0]);
  let last = Infinity, lateralMin = 0, lateralMax = 0, low = Infinity, high = -Infinity;
  for (let i = 0; i <= duration * 60; i++) {
    const { subject } = positions(i / 60);
    const radius = subject.distanceTo(launch);
    assert.ok(radius < last);
    last = radius;
    lateralMin = Math.min(lateralMin, subject.x);
    lateralMax = Math.max(lateralMax, subject.x);
    low = Math.min(low, subject.y);
    high = Math.max(high, subject.y);
  }
  assert.ok(lateralMin < -15 && lateralMax > 15 && high - low > 12);
  assert.ok(exerciseFrame(contactTime - 1/60).range >= 2.5);
  assert.ok(exerciseFrame(contactTime).range < 2.5);
});
