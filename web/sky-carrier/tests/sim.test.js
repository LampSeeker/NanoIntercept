import test from 'node:test';
import assert from 'node:assert/strict';
import { generateEngagement } from '../src/replay/sim.js';

test('closed-loop 3D APN intercepts evading FPV target across random seeds', () => {
  let hits = 0;
  for (let seed = 101; seed <= 115; seed++) {
    const run = generateEngagement(seed, { fps: 30, latency: 33 });
    assert.ok(run.tgtAlt >= 30 && run.tgtAlt <= 120, `alt ${run.tgtAlt}`);
    assert.ok(run.tgtSpeed >= 28 && run.tgtSpeed <= 38, `tgtSpeed ${run.tgtSpeed}`);
    assert.ok(run.obsSpeed >= 50 && run.obsSpeed <= 65, `obsSpeed ${run.obsSpeed}`);
    assert.ok(run.frames.length > 30, 'enough frames');
    if (run.contactTime !== null) {
      hits++;
      assert.ok(run.contactTime > 1.5 && run.contactTime < 12.0, `realistic flight time ${run.contactTime}`);
      assert.ok(run.closest <= 2.0, `closest ${run.closest}`);
    }
  }
  assert.ok(hits >= 13, `expected >= 13/15 intercepts, got ${hits}/15`);
});

test('target stays inside 160 degree OV5647 FOV during terminal vision phase', () => {
  const run = generateEngagement(42, { fps: 30, latency: 33 }, { maxVisionRange: 35, fovDeg: 160 });
  const terminal = run.frames.filter((f) => !f.confirmed && f.inRange);
  assert.ok(terminal.length > 0, 'enters 35m terminal phase');
  const inFovCount = terminal.filter((f) => f.inside).length;
  assert.ok(inFovCount / terminal.length >= 0.9, `FOV coverage ${inFovCount}/${terminal.length}`);
});
