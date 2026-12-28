import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { Vector3 } from 'three';
import factory from '@0x62/jsbsim-wasm/wasm/module';
import { createCessna } from '../src/flight/cessna.js';

const read = (name) => readFileSync(new URL(`../src/flight/c172p/${name}`, import.meta.url), 'utf8');
const cessna = await createCessna({ moduleFactory: factory, wasmUrl: import.meta.resolve('@0x62/jsbsim-wasm/wasm/binary') }, {
  'aircraft/c172p/c172p.xml': read('c172p.xml'), 'engine/eng_io320.xml': read('eng_io320.xml'), 'engine/prop_75in2f.xml': read('prop_75in2f.xml'),
});
const { state } = cessna;
const START = { position: [-2600, 320, 260], heading: 92, knots: 105 };
const idle = { pitch: 0, roll: 0, yaw: 0, throttle: 0 };
const run = (seconds, input = {}) => { for (let i = 0; i < seconds * 120 && !state.crashed; i++) cessna.step({ ...idle, ...input }); };

test('hands-off flight stays level and heads east with lift near the weight', () => {
  cessna.reset(START);
  run(40);
  assert.ok(!state.crashed && Math.abs(state.climb) < 3, `climb ${state.climb}`);
  assert.ok(state.position.x > -1200 && Math.abs(state.position.z - 260) < 500, `${state.position.toArray()}`);
  assert.ok(state.speed > 40 && state.speed < 65, `speed ${state.speed}`);
  assert.ok(state.lift > 7000 && state.lift < 12000 && state.drag > 300, `${state.lift} ${state.drag}`);
  assert.ok(new Vector3(0, 0, -1).applyQuaternion(state.rotation).dot(state.velocity.clone().normalize()) > .98);
});

const up = () => new Vector3(0, 1, 0).applyQuaternion(state.rotation).y;
const HIGH = { ...START, position: [-2600, 700, 260] };

test('holding a roll key goes all the way round in both directions', () => {
  for (const roll of [1, -1]) {
    cessna.reset(HIGH);
    run(1, { roll });
    assert.ok(new Vector3(roll, 0, 0).applyQuaternion(state.rotation).y < -.4, 'the wing on that side drops');
    const until = (done) => { let t = 0; while (!done() && t < 10) { run(.05, { roll }); t += .05; } return t; };
    const seconds = 1 + until(() => up() < -.7) + until(() => up() > .6);
    assert.ok(seconds < 8 && state.position.y > 550, `${roll}: ${seconds} s, ${state.position.y} m`);
  }
});

test('a dive followed by a pull completes a loop', () => {
  cessna.reset({ ...HIGH, knots: 120 });
  run(1, { pitch: -1, throttle: 1 });
  run(2, { throttle: 1 });
  let lowest = 1;
  for (let i = 0; i < 100; i++) { run(.1, { pitch: 1 }); lowest = Math.min(lowest, up()); }
  assert.ok(lowest < -.9 && up() > .9, `${lowest} ${up()}`);
});

test('banking right and pulling turns right with more than 1 G', () => {
  cessna.reset(HIGH);
  run(.9, { roll: 1 });
  run(3, { pitch: .5 });
  assert.ok(state.velocity.z > 15 && state.load > 1.5, `${state.velocity.z} ${state.load}`);
});

test('the rudder moves the nose to the side of the key', () => {
  for (const yaw of [1, -1]) {
    cessna.reset({ ...HIGH, heading: 90 });
    run(1, { yaw });
    assert.ok(new Vector3(0, 0, -1).applyQuaternion(state.rotation).z * yaw > .1);
  }
});

test('low power with the nose held up reaches the stall, and a dive ends at the ground', () => {
  cessna.reset({ ...START, position: [-2600, 900, 260] });
  let alpha = 0;
  for (let i = 0; i < 40; i++) { run(1, { pitch: 1, throttle: -1 }); alpha = Math.max(alpha, state.alpha); }
  assert.ok(alpha > 14, `alpha ${alpha}`);
  cessna.reset(START);
  run(60, { pitch: -1 });
  assert.ok(state.crashed);
  cessna.reset(START);
  assert.ok(!state.crashed && state.distance === 0 && Math.abs(state.position.y - 320) < 1);
});
