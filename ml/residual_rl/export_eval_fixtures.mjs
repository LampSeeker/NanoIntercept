import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { generateEngagement } from '../../web/sky-carrier/src/replay/sim.js';

const here = dirname(fileURLToPath(import.meta.url));
const outPath = resolve(here, 'fixtures/eval_200_seeds.json');
mkdirSync(dirname(outPath), { recursive: true });

const round = (v, n = 5) => Number(v.toFixed(n));
const vec3 = (v) => [round(v.x), round(v.y), round(v.z)];

const seeds = [];
let hits = 0;

for (let seed = 1000; seed < 1200; seed++) {
  const run = generateEngagement(seed, { fps: 30, latency: 33 }, {
    guidanceLaw: 'ogl_singer_fov',
    physicsMode: '6dof',
    camTiltDeg: 25,
    navConstant: 4.2,
    singerTauM: 0.32,
    fovDeg: 160,
    maxVisionRange: 35,
    evasionG: 1.5,
    targetSpeed: 35,
  });
  if (run.contactTime !== null) hits++;

  const f0 = run.frames[0];
  const lastEvadeIdx = run.frames.findIndex((f) => f.confirmed || f.missed);
  const endIdx = lastEvadeIdx >= 0 ? Math.min(run.frames.length - 1, lastEvadeIdx + 4) : run.frames.length - 1;
  const tgtFrames = [];
  for (let i = 0; i <= endIdx; i++) {
    const f = run.frames[i];
    tgtFrames.push([
      round(f.time, 5),
      round(f.subject.x, 4),
      round(f.subject.y, 4),
      round(f.subject.z, 4),
      round(f.subjectVelocity.x, 4),
      round(f.subjectVelocity.y, 4),
      round(f.subjectVelocity.z, 4),
    ]);
  }

  const tgtGoal = run.targetGoal;
  const tgtSpawn = f0.subject;
  const dx = tgtGoal.x - tgtSpawn.x;
  const dy = tgtGoal.y - tgtSpawn.y;
  const dz = tgtGoal.z - tgtSpawn.z;
  const len = Math.hypot(dx, dy, dz) || 1;

  seeds.push({
    seed,
    obsPos0: vec3(f0.observer),
    obsVel0: vec3(f0.observerVelocity),
    obsSpeed: round(run.obsSpeed, 5),
    tgtSpeed: round(run.tgtSpeed, 5),
    corridorDir: [round(dx / len, 6), round(dy / len, 6), round(dz / len, 6)],
    jsBaseline: {
      hit: run.contactTime !== null,
      contactTime: run.contactTime !== null ? round(run.contactTime, 5) : null,
      missTime: run.missTime !== null ? round(run.missTime, 5) : null,
      closest: round(run.closest, 5),
      outcome: run.outcome,
    },
    tgtFrames,
  });
}

writeFileSync(outPath, JSON.stringify({
  meta: {
    seedStart: 1000,
    seedCount: 200,
    hits,
    guidanceLaw: 'ogl_singer_fov',
    physicsMode: '6dof',
    camTiltDeg: 25,
    evasionG: 1.5,
    targetSpeed: 35,
    fps: 30,
    latencyMs: 33,
    frameDt: 1 / 60,
  },
  seeds,
}));

console.log(`Exported ${seeds.length} seeds (JS hits=${hits}/200) -> ${outPath}`);
