import test from 'node:test';
import assert from 'node:assert/strict';
import { Quaternion, Vector3 } from 'three';
import { createDrone, HOVER, pull } from '../src/flight/drone.js';

const { state, reset, step } = createDrone();
const START = { position: [0, 100, 0], heading: 90 };
const fly = (seconds, input = {}) => { for (let i = 0; i < seconds * 120 && !state.crashed; i++) step({ pitch: 0, roll: 0, yaw: 0, throttle: 0, ...input }); };
const axis = (x, y, z) => new Vector3(x, y, z).applyQuaternion(state.rotation);

test('thrust follows the published motor table', () => {
  assert.ok(Math.abs(pull(.8) / 9.80665 * 1000 - 1248) < 1 && Math.abs(pull(1) / 9.80665 * 1000 - 1678) < 1);
  assert.ok(HOVER > .33 && HOVER < .37);
  for (let u = .01; u <= 1; u += .01) assert.ok(pull(u) > pull(u - .01));
});

test('it hovers hands-off and climbs with throttle', () => {
  reset(START);
  fly(5);
  assert.ok(Math.abs(state.position.y - 100) < .5 && Math.abs(state.load - 1) < .02);
  fly(1, { throttle: 1 });
  assert.ok(state.climb > 5);
});

test('keys turn the matching way and the attitude stays after release', () => {
  reset(START); fly(.3, { roll: 1 }); assert.ok(axis(0, 1, 0).z > .2, 'heading east, a right roll leans south');
  reset(START); fly(.5, { yaw: 1 }); assert.ok(axis(0, 0, -1).z > .2, 'a right yaw turns the nose south');
  reset(START); fly(.2, { pitch: -1 }); fly(.5);
  const nose = axis(0, 0, -1).y;
  fly(1);
  assert.ok(nose < -.2 && Math.abs(axis(0, 0, -1).y - nose) < .02 && state.velocity.x > 2);
});

test('holding roll flips it all the way round', () => {
  reset(START);
  let lowest = 1, t = 0;
  while (t < 3 && !(lowest < -.95 && axis(0, 1, 0).y > .95)) { fly(.02, { roll: 1 }); t += .02; lowest = Math.min(lowest, axis(0, 1, 0).y); }
  assert.ok(t < 2, `${t}`);
});

test('top level speed is between 100 and 120 km/h', () => {
  reset({ ...START, position: [0, 3000, 0] });
  state.rotation.premultiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), -72 * Math.PI / 180));
  state.throttle = 1;
  fly(8);
  const speed = Math.hypot(state.velocity.x, state.velocity.z) * 3.6;
  assert.ok(Math.abs(state.climb) < 4 && speed > 100 && speed < 120, `${speed} km/h, climb ${state.climb}`);
});

test('the battery drains at the hover current and the motors stop when it is empty', () => {
  reset({ ...START, position: [0, 9000, 0] });
  fly(30);
  const minutes = .5 / (1 - state.charge);
  assert.ok(minutes > 6.5 && minutes < 8, `${minutes} min hover`);
  state.charge = 0;
  fly(1);
  assert.ok(state.thrust < .1 && state.climb < -5);
});

test('a soft touchdown rests on the runway and can take off, a drop crashes', () => {
  reset({ position: [-500, 1.8, 0], heading: 90 });
  state.throttle = .32;
  fly(3);
  assert.ok(!state.crashed && state.height < .01 && state.speed < .1);
  fly(1.5, { throttle: 1 });
  assert.ok(state.height > .5);
  reset({ position: [-500, 40, 0], heading: 90 });
  state.throttle = 0;
  fly(6);
  assert.ok(state.crashed);
});
