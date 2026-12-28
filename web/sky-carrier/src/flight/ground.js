import { ImprovedNoise } from 'three/addons/math/ImprovedNoise.js';

const perlin = new ImprovedNoise();
export const noise = (x, z, scale, seed = 0) => perlin.noise(x / scale + 91.3, seed + .37, z / scale - 47.1);
export const smooth = (a, b, x) => {
  const k = Math.min(1, Math.max(0, (x - a) / (b - a)));
  return k * k * (3 - 2 * k);
};

export const RUNWAY = { length: 1800, width: 45 };
export const RUNWAY_HEIGHT = 1.5;
export const LAKE = -26;
export const onRunway = (x, z) => Math.abs(x) < RUNWAY.length / 2 + 30 && Math.abs(z) < RUNWAY.width / 2 + 10;

// Metres above sea level. The runway area is flat and the hills grow with distance.
export function heightAt(x, z) {
  const flat = smooth(300, 1500, Math.hypot(Math.max(0, Math.abs(x) - 1100), z));
  const far = smooth(9000, 22000, Math.hypot(x, z));
  const hills = 95 * noise(x, z, 3100) + 28 * noise(x, z, 850, 3);
  const ridges = far * (260 + 950 * Math.abs(noise(x, z, 6200, 7)) + 160 * noise(x, z, 1500, 9));
  return Math.max(LAKE, flat * (hills + 12) + ridges);
}

export const forestAt = (x, z) => smooth(.02, .1, noise(x, z, 1500, 21) + .55 * noise(x, z, 420, 23))
  * smooth(250, 700, Math.hypot(Math.max(0, Math.abs(x) - 1000), z));
