import test from 'node:test';
import assert from 'node:assert/strict';
import { Vector3 } from 'three';
import { buildFlights, createState, DURATION, sample } from '../src/flight/flights.js';
import { heightAt } from '../src/flight/ground.js';

const { flights, events } = buildFlights();
const state = createState();

test('every aircraft stays above the ground with plausible motion', () => {
  for (const { name, track } of flights) {
    for (let t = 0; t <= DURATION; t += .25) {
      const { position: p, speed, load } = sample(track, t, state);
      assert.ok(p.y - heightAt(p.x, p.z) > 60, `${name} clearance at ${t}s`);
      assert.ok(speed > 15 && speed < 260, `${name} speed ${speed} at ${t}s`);
      assert.ok(load > -3 && load < 9, `${name} load ${load} at ${t}s`);
    }
  }
});

test('the lead is inverted at the top of the loop and events are ordered', () => {
  assert.deepEqual(events.map((e) => e.name), ['공중제비', '360° 선회', '편대 산개', '재집결']);
  let top = { y: 0 };
  for (let t = events[0].t; t < events[1].t; t += .1) {
    const { position, rotation } = sample(flights[0].track, t, state);
    if (position.y > top.y) top = { y: position.y, up: new Vector3(0, 1, 0).applyQuaternion(rotation).y };
  }
  assert.ok(top.up < -.9, `up.y ${top.up}`);
});

test('sampling clamps to the recording and reports distance', () => {
  const end = sample(flights[0].track, DURATION, createState());
  assert.deepEqual(sample(flights[0].track, DURATION + 50, createState()), end);
  assert.ok(Math.abs(end.distance / DURATION - 160) < 40);
});
