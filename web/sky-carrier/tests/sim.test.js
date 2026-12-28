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
