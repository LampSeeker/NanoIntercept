import { Euler, Quaternion, Vector3 } from 'three';
import { JSBSimSdk } from '@0x62/jsbsim-wasm';
import { heightAt, onRunway, RUNWAY_HEIGHT } from './ground.js';

const FT = .3048, LBF = 4.4482216, RAD = Math.PI / 180;
export const STEP = 1 / 120;
const clamp = (v, limit = 1) => Math.max(-limit, Math.min(limit, v));

// JSBSim owns the flight physics. This wrapper adds keyboard-friendly rate control and scene coordinates.
export async function createCessna(options, files) {
  const sdk = await JSBSimSdk.create({ ...options, log: { console: false } });
  for (const [path, text] of Object.entries(files)) sdk.writeDataFile(path, text);
  if (!sdk.loadModel('c172p')) throw new Error('JSBSim could not load the aircraft');
  sdk.setDt(STEP);
  const get = (name) => sdk.getPropertyValue(name), set = (name, value) => sdk.setPropertyValue(name, value);
  const state = { position: new Vector3(), velocity: new Vector3(), rotation: new Quaternion() };
  const euler = new Euler(0, 0, 0, 'YXZ');
  let trim;

  function read() {
    state.velocity.set(get('velocities/v-east-fps'), -get('velocities/v-down-fps'), -get('velocities/v-north-fps')).multiplyScalar(FT);
    state.position.y = get('position/h-sl-ft') * FT;
    state.rotation.setFromEuler(euler.set(get('attitude/theta-rad'), -get('attitude/psi-rad'), -get('attitude/phi-rad')));
    state.speed = state.velocity.length();
    state.climb = state.velocity.y;
    state.load = get('accelerations/Nz');
    state.mach = get('velocities/mach');
    state.alpha = get('aero/alpha-deg');
    state.lift = get('forces/fwz-aero-lbs') * LBF;
    state.drag = get('forces/fwx-aero-lbs') * LBF;
  }

  function reset({ position: [x, y, z], heading, knots }) {
    trim = 0;
    state.position.set(x, y, z);
    state.distance = 0;
    state.throttle = .75;
    state.crashed = false;
    for (const [name, value] of Object.entries({
      'lat-gc-deg': 0, 'long-gc-deg': 0, 'h-sl-ft': y / FT, 'psi-true-deg': heading, 'theta-deg': 1, 'phi-deg': 0, 'vc-kts': knots,
    })) set(`ic/${name}`, value);
    if (!sdk.runIc()) throw new Error('JSBSim could not start the flight');
    set('propulsion/set-running', -1);
    set('fcs/mixture-cmd-norm', .9);
    read();
  }

  // Inputs run from -1 to 1: pitch up, roll right, yaw right, throttle change.
  function step(input) {
    state.throttle = Math.min(1, Math.max(0, state.throttle + input.throttle * STEP * .5));
    const phi = get('attitude/phi-rad'), theta = get('attitude/theta-rad');
    // Keys command a rotation rate, so holding one rolls or loops all the way round. Hands off, the
    // aircraft stops rotating, and it eases back to level only when it is already close to upright.
    const upright = Math.abs(phi) < 30 * RAD && Math.abs(theta) < 30 * RAD;
    const rollRate = input.roll ? input.roll * 120 * RAD : upright ? -phi : 0;
    const pitchRate = input.pitch ? input.pitch * 45 * RAD : upright ? (1.5 * RAD - theta) * .8 : 0;
    const error = pitchRate - get('velocities/q-rad_sec');
    trim = clamp(trim + error * STEP * 1.5, .5);
    set('fcs/throttle-cmd-norm', state.throttle);
    set('fcs/aileron-cmd-norm', clamp(2 * (rollRate - get('velocities/p-rad_sec'))));
    set('fcs/elevator-cmd-norm', clamp(-2 * error - trim));
    set('fcs/rudder-cmd-norm', -input.yaw * .5); // JSBSim's positive rudder turns this aircraft left
    const p = state.position, runway = onRunway(p.x, p.z), ground = heightAt(p.x, p.z) + (runway ? RUNWAY_HEIGHT : 0);
    set('position/terrain-elevation-asl-ft', ground / FT);
    sdk.run();
    read();
    p.x += state.velocity.x * STEP;
    p.z += state.velocity.z * STEP;
    state.distance += state.speed * STEP;
    // Gentle runway landings roll out on JSBSim's landing gear. Any other contact ends the flight.
    state.crashed = p.y - ground < 1.8 && (!runway || state.climb < -4 || Math.abs(get('attitude/phi-rad')) > .35);
  }
  const kn = (n) => `${(n / 1000).toFixed(1)} kN`;
  const readout = () => `출력 ${(state.throttle * 100).toFixed(0)}%   양력 ${kn(state.lift)}   항력 ${kn(state.drag)}   받음각 ${state.alpha.toFixed(1)}°${state.alpha > 15 ? '   실속!' : ''}`;
  return { state, reset, step, readout };
}
