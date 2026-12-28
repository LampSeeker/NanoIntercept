import test from 'node:test';
import assert from 'node:assert/strict';
import { createQuality } from '../src/flight/quality.js';

// `cost` maps the resolution scale to a frame interval in ms.
function play(cost, frames = 4000, quality = createQuality()) {
  let scale = 1;
  const seen = new Set([scale]);
  for (let i = 0; i < frames; i++) seen.add(scale = quality(cost(scale)));
  return { scale, seen };
}

test('a fast GPU keeps full resolution, even with single stalls', () => {
  assert.equal(play(() => 10).seen.size, 1);
  let i = 0;
  assert.equal(play(() => ++i % 200 ? 16.7 : 400).seen.size, 1);
});

test('a slow GPU settles where frames are on time', () => {
  const { scale } = play((s) => Math.max(16.7, 40 * s * s));
  assert.ok(scale >= .5 && scale < .75, `${scale}`);
});

test('a browser frame cap does not cost resolution', () => {
  assert.equal(play(() => 33.3).scale, 1);
});

test('resolution returns after a temporary slowdown', () => {
  let i = 0;
  assert.equal(play((s) => ++i < 200 ? 40 * s : 10).scale, 1);
});
