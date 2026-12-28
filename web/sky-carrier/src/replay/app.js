import { createScene } from './scene.js';
import { createInstruments } from './instruments.js';
import { readTiming } from './vision.js';
import { bindPathEditor } from './path-editor.js';
import { generateEngagement } from './sim.js';

const get = (id) => document.getElementById(id);
const setText = (id, text) => {
  const el = get(id);
  if (el && el.textContent !== text) el.textContent = text;
};

const appRoot = get('app-root');
const panelToggle = get('panel-toggle');
const panelTemplate = get('panel-template');
const moreMenu = get('more-menu');
const hud = {
  viewport: get('viewport'),
  play: get('play'),
  speed: get('speed'),
  scrub: get('scrub'),
  duration: get('duration'),
  time: get('time'),
  events: get('events'),
  notice: get('notice'),
  drawPanel: get('draw-panel'),
  sensorGuide: get('sensor-guide'),
  targetTag: get('target-tag'),
  observerTag: get('observer-tag'),
  pageTitle: get('page-title'),
};

const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const viewButtons = [...document.querySelectorAll('[data-view]')];

let scene;
let instruments;
let editor;
let replay;
let errors = [];
let maximumError = 1;
let timestamp = 0;
let playing = false;
let index = -1;
let prior = 0;
let mode = 'exterior';
let drawing = false;

const benchParams = { confidence: 0.35, weight: 1.0, occlusion: 2.30 };
const overlays = { paths: true, vector: true, cone: true };
const sandbox = {
  guidanceLaw: 'ogl_singer_fov',
  physicsMode: '3dof',
  camTiltDeg: 25,
  navConstant: 4.2,
  singerTauM: 0.32,
  fovDeg: 160,
  maxVisionRange: 35,
  evasionG: 3.2,
  targetSpeed: 35,
};

let defaultTiming = readTiming({});
let bundledTiming = defaultTiming;
let timing = defaultTiming;

const worker = typeof Worker === 'function' && typeof WebAssembly === 'object'
  ? new Worker(new URL('./core-worker.js', import.meta.url), { type: 'module' }) : null;
const wasmUrl = new URL(`${import.meta.env.BASE_URL}replay/core.js`, location.href).href;
let runId = 0;
let runTimer;
let workerReady = false;
let imported = false;

let engagement;
let engagementTime = 0;
let autoNextTimer = 0;
let currentSeed = Math.floor(Date.now() % 100000);
let mountedPanel = null;
let needsRender = true;
const markDirty = () => { needsRender = true; };

function notify(message) {
  const txt = message || (!scene ? 'WebGL is unavailable.' : '');
  hud.notice.hidden = !txt;
  hud.notice.textContent = txt;
}

function timecode(seconds) {
  const tenths = Math.floor(seconds * 10 + 0.00001);
  const minutes = String(Math.floor(tenths / 600)).padStart(2, '0');
  const rest = String(Math.floor(tenths / 10) % 60).padStart(2, '0');
  return `${minutes}:${rest}.${tenths % 10}`;
}

function lastTime() {
  return replay.frames.at(-1).t;
}

function frameAt(t) {
  let lo = 0, hi = replay.frames.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (replay.frames[mid].t <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

function setPlaying(value) {
  playing = value;
  hud.play.textContent = value ? 'Ⅱ' : '▶';
  hud.play.setAttribute('aria-label', value ? 'Pause' : 'Play');
}

function toggle() {
  if (!engagement && !replay) return;
  if (!playing && engagement && engagementTime >= engagement.duration) engagementTime = 0;
  setPlaying(!playing);
}

function launchEngagement(seed, autoPlay = true) {
  currentSeed = seed >>> 0;
  engagement = generateEngagement(currentSeed, timing, sandbox);
  engagementTime = 0;
  autoNextTimer = 0;
  scene?.setEngagement(engagement);
  hud.duration.textContent = timecode(engagement.duration);
  hud.scrub.max = engagement.duration;
  hud.scrub.value = 0;
  if (replay) showGaps();
  markDirty();
  if (autoPlay) setPlaying(true);
}

function spawnEngagement(autoPlay = true) {
  launchEngagement((currentSeed + 1 + Math.floor(Math.random() * 997)) >>> 0, autoPlay);
}

function relaunchEngagement() {
  launchEngagement(currentSeed, true);
}

function showGaps() {
  if (!replay) return;
  hud.events.replaceChildren();
  const addGap = (start, end) => {
    const mark = document.createElement('b');
    mark.style.left = `${(start / lastTime()) * 100}%`;
    mark.style.width = `${((end - start) / lastTime()) * 100}%`;
    hud.events.append(mark);
  };
  let start = null;
  for (const f of replay.frames) {
    if (!f.det && start === null) start = f.t;
    if (f.det && start !== null) {
      addGap(start, f.t);
      start = null;
    }
  }
  if (start !== null) addGap(start, lastTime());
  const eventMark = document.createElement('b');
  eventMark.className = 'contact-mark';
  eventMark.style.left = engagement?.contactTime
    ? `${(engagement.contactTime / engagement.duration) * 100}%`
    : '85%';
  hud.events.append(eventMark);
}

function drawEstimate() {
  const canvas = get('estimate-plot');
  if (!canvas || !replay || index < 0) return;
  const ctx = canvas.getContext('2d');
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (!ctx || !width || !height) return;
  const dpi = Math.min(devicePixelRatio, 2);
  canvas.width = Math.round(width * dpi);
  canvas.height = Math.round(height * dpi);
  ctx.scale(dpi, dpi);
  const traces = [['truth', '#b85454'], ['estimate', '#5c8cb5']];
  const samples = replay.frames.slice(Math.max(0, index - 60), index + 1);
  const center = replay.frames[index].truth;
  let scale = Math.min(width, height) / 2;
  for (const f of samples) {
    for (const [key] of traces) {
      const p = f[key];
      if (!p) continue;
      scale = Math.min(scale, (width / 2 - 6) / Math.max(0.01, Math.abs(p[0] - center[0])),
        (height / 2 - 6) / Math.max(0.01, Math.abs(p[2] - center[2])));
    }
  }
  ctx.translate(width / 2, height / 2);
  ctx.strokeStyle = '#1f2632';
  ctx.beginPath();
  ctx.moveTo(0, -height / 2); ctx.lineTo(0, height / 2);
  ctx.moveTo(-width / 2, 0); ctx.lineTo(width / 2, 0);
  ctx.stroke();
  for (const [key, color] of traces) {
    let pen = false;
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    for (const f of samples) {
      const p = f[key];
      if (!p) { pen = false; continue; }
      const x = (p[0] - center[0]) * scale, y = (center[2] - p[2]) * scale;
      if (pen) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
      if (f === samples.at(-1)) ctx.fillRect(x - 2, y - 2, 4, 4);
      pen = true;
    }
    ctx.stroke();
  }
}

function drawChart() {
  const chartCanvas = get('chart');
  if (!chartCanvas || !replay || index < 0) return;
  drawEstimate();
  const ctx = chartCanvas.getContext('2d');
  const width = chartCanvas.clientWidth, height = chartCanvas.clientHeight;
  if (!ctx || !width || !height) return;
  const dpi = Math.min(devicePixelRatio, 2);
  chartCanvas.width = Math.round(width * dpi);
  chartCanvas.height = Math.round(height * dpi);
  ctx.scale(dpi, dpi);
  const inset = 6;
  const x = (t) => inset + (t / lastTime()) * (width - inset * 2);
  const y = (err) => height - inset - (err / maximumError) * (height - inset * 2);
  ctx.lineWidth = 1;
  ctx.strokeStyle = '#1f2632';
  for (const frac of [0, 0.5, 1]) {
    ctx.beginPath();
    ctx.moveTo(inset, y(frac * maximumError));
    ctx.lineTo(width - inset, y(frac * maximumError));
    ctx.stroke();
  }
  ctx.strokeStyle = '#8b99ab';
  ctx.beginPath();
  let active = false;
  replay.frames.forEach((f, i) => {
    const val = errors[i];
    if (val === null) { active = false; return; }
    if (active) ctx.lineTo(x(f.t), y(val));
    else ctx.moveTo(x(f.t), y(val));
    active = true;
  });
  ctx.stroke();
  const cursor = x(replay.frames[index].t);
  ctx.strokeStyle = '#5c8cb5';
  ctx.beginPath();
  ctx.moveTo(cursor, inset);
  ctx.lineTo(cursor, height - inset);
  ctx.stroke();
}

function syncBenchSummary() {
  if (!replay || !mountedPanel) return;
  const samples = errors.filter((v) => v !== null);
  const mean = samples.length ? samples.reduce((s, v) => s + v, 0) / samples.length : 0;
  setText('coverage', `${((samples.length / replay.frames.length) * 100).toFixed(1)}%`);
  setText('mean-error', samples.length ? `${mean.toFixed(2)} m` : '—');
  setText('errors', `${replay.crcErrors} / ${replay.lengthErrors}`);
  if (index >= 0 && replay.frames[index]) {
    const f = replay.frames[index];
    const err = errors[index];
    setText('error-value', err === null ? '—' : `${err.toFixed(2)} m`);
    setText('tracking', f.lock < 0 ? 'NO TRACK' : f.status ? `STATUS ${f.status}` : 'TRACKING');
  }
  drawChart();
}

function syncMountedPanel() {
  if (!mountedPanel) return;
  for (const btn of mountedPanel.querySelectorAll('#guidance-law-group [data-law]')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.law === sandbox.guidanceLaw));
  }
  for (const btn of mountedPanel.querySelectorAll('#physics-mode-group [data-physics]')) {
    btn.setAttribute('aria-pressed', String(btn.dataset.physics === sandbox.physicsMode));
  }
  const setSlider = (id, val, label) => {
    const input = get(id);
    if (input) input.value = val;
    setText(`${id}-value`, label);
  };
  setSlider('cam-tilt', sandbox.camTiltDeg, `${Math.round(sandbox.camTiltDeg)}°`);
  setSlider('nav-n', sandbox.navConstant, sandbox.navConstant.toFixed(1));
  setSlider('singer-tau', sandbox.singerTauM, `${sandbox.singerTauM.toFixed(2)} s`);
  setSlider('fov-deg', sandbox.fovDeg, `${Math.round(sandbox.fovDeg)}°`);
  setSlider('vision-range', sandbox.maxVisionRange, `${Math.round(sandbox.maxVisionRange)} m`);
  setSlider('latency', timing.latency, `${Math.round(timing.latency)} ms`);
  setSlider('evasion-g', sandbox.evasionG, `${sandbox.evasionG.toFixed(1)} G`);
  setSlider('target-speed', sandbox.targetSpeed, `${Math.round(sandbox.targetSpeed)} m/s`);
  setSlider('fps', timing.fps, `${Math.round(timing.fps)} FPS`);

  for (const [id, key] of [['paths', 'paths'], ['vector', 'vector'], ['cone', 'cone']]) {
    get(id)?.setAttribute('aria-pressed', String(overlays[key]));
  }

  setSlider('confidence', benchParams.confidence, benchParams.confidence.toFixed(2));
  setSlider('weight', benchParams.weight, `${benchParams.weight.toFixed(1)}x`);
  setSlider('occlusion', benchParams.occlusion, `${benchParams.occlusion.toFixed(2)} s`);
  for (const id of ['confidence', 'weight', 'occlusion']) {
    const el = get(id);
    if (el) el.disabled = imported || !workerReady;
  }
  setText('reset-params', imported ? '벤치 열기' : '기본값');
  syncBenchSummary();
}

function unmountPanel() {
  if (mountedPanel) {
    mountedPanel.remove();
    mountedPanel = null;
  }
  panelToggle.setAttribute('aria-expanded', 'false');
}

function mountPanel() {
  if (mountedPanel) return;
  const frag = panelTemplate.content.cloneNode(true);
  appRoot.append(frag);
  mountedPanel = get('control-panel');
  panelToggle.setAttribute('aria-expanded', 'true');

  get('panel-close')?.addEventListener('click', () => {
    unmountPanel();
    panelToggle.focus();
  });
  get('relaunch-sim')?.addEventListener('click', relaunchEngagement);
  get('reset-timing')?.addEventListener('click', () => {
    timing = defaultTiming;
    sandbox.guidanceLaw = 'ogl_singer_fov';
    sandbox.physicsMode = '3dof';
    sandbox.camTiltDeg = 25;
    sandbox.navConstant = 4.2;
    sandbox.singerTauM = 0.32;
    sandbox.fovDeg = 160;
    sandbox.maxVisionRange = 35;
    sandbox.evasionG = 3.2;
    sandbox.targetSpeed = 35;
    syncMountedPanel();
    relaunchEngagement();
  });
  for (const btn of mountedPanel.querySelectorAll('#guidance-law-group [data-law]')) {
    btn.addEventListener('click', () => {
      sandbox.guidanceLaw = btn.dataset.law;
      syncMountedPanel();
      relaunchEngagement();
    });
  }
  for (const btn of mountedPanel.querySelectorAll('#physics-mode-group [data-physics]')) {
    btn.addEventListener('click', () => {
      sandbox.physicsMode = btn.dataset.physics;
      syncMountedPanel();
      relaunchEngagement();
    });
  }
  for (const [id, key] of [
    ['cam-tilt', 'camTiltDeg'],
    ['nav-n', 'navConstant'],
    ['singer-tau', 'singerTauM'],
    ['fov-deg', 'fovDeg'],
    ['vision-range', 'maxVisionRange'],
    ['evasion-g', 'evasionG'],
    ['target-speed', 'targetSpeed'],
  ]) {
    get(id)?.addEventListener('input', (e) => {
      sandbox[key] = e.target.valueAsNumber;
      syncMountedPanel();
      relaunchEngagement();
    });
  }
  get('latency')?.addEventListener('input', (e) => {
    timing = { fps: timing.fps, latency: Math.round(e.target.valueAsNumber), source: 'MANUAL' };
    syncMountedPanel();
    relaunchEngagement();
  });
  get('fps')?.addEventListener('input', (e) => {
    timing = { fps: Math.round(e.target.valueAsNumber), latency: timing.latency, source: 'MANUAL' };
    syncMountedPanel();
  });
  for (const [id, key] of [['paths', 'paths'], ['vector', 'vector'], ['cone', 'cone']]) {
    get(id)?.addEventListener('click', () => {
      overlays[key] = !overlays[key];
      scene?.setOptions({ ...overlays });
      markDirty();
      syncMountedPanel();
    });
  }
  for (const [id, key] of [['confidence', 'confidence'], ['weight', 'weight'], ['occlusion', 'occlusion']]) {
    get(id)?.addEventListener('input', (e) => {
      benchParams[key] = e.target.valueAsNumber;
      syncMountedPanel();
      runExperiment(85);
    });
  }
  get('reset-params')?.addEventListener('click', () => {
    benchParams.confidence = 0.35;
    benchParams.weight = 1.0;
    benchParams.occlusion = 2.30;
    syncMountedPanel();
    runExperiment();
  });
  mountedPanel.querySelector('.bench-section')?.addEventListener('toggle', () => syncBenchSummary());
  get('open')?.addEventListener('click', () => get('file')?.click());
  get('file')?.addEventListener('change', async (e) => {
    const file = e.target.files?.[0];
    if (file) {
      try {
        loadReplay(JSON.parse(await file.text()), 0, false, true);
        imported = true;
        ++runId;
        clearTimeout(runTimer);
        syncMountedPanel();
        notify('');
      } catch (err) {
        notify(`Could not open replay: ${err.message}`);
      }
    }
    e.target.value = '';
  });

  syncMountedPanel();
}

panelToggle.addEventListener('click', () => {
  if (mountedPanel) unmountPanel();
  else mountPanel();
});

function validate(data) {
  const vec = (v) => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite);
  const count = (v) => Number.isSafeInteger(v) && v >= 0;
  if (!data || data.version !== 1 || typeof data.name !== 'string' || typeof data.source !== 'string' ||
      !Array.isArray(data.frames) || data.frames.length < 2 ||
      !count(data.crcErrors) || !count(data.lengthErrors)) throw new Error('Expected a version 1 replay file.');
  for (const [i, f] of data.frames.entries()) {
    if (!f || !Number.isFinite(f.t) || (i === 0 ? f.t !== 0 : f.t <= data.frames[i - 1].t) ||
        !count(f.id) || (i && f.id <= data.frames[i - 1].id) || !count(f.det) || !count(f.tracks) ||
        !Number.isSafeInteger(f.lock) || !vec(f.truth) || (f.estimate !== null && !vec(f.estimate)) ||
        (f.a !== null && !vec(f.a)) || (f.status !== null && !count(f.status))) {
      throw new Error(`Invalid data at frame ${i + 1}.`);
    }
  }
  return data;
}

function seek(value) {
  if (!replay) return;
  timestamp = Math.min(lastTime(), Math.max(0, value));
  const nextIndex = frameAt(timestamp);
  if (nextIndex !== index) {
    index = nextIndex;
    syncBenchSummary();
  }
}

function loadReplay(data, start = 0, resume = false, fromFile = false) {
  const validated = validate(data);
  if (fromFile) {
    defaultTiming = readTiming(validated);
    timing = defaultTiming;
  }
  const errorSamples = validated.frames.map(({ truth, estimate }) => estimate
    ? Math.hypot(...truth.map((axis, i) => axis - estimate[i])) : null);
  replay = validated;
  errors = errorSamples;
  maximumError = errorSamples.reduce((peak, v) => Math.max(peak, v ?? 0), 0.5);
  hud.duration.textContent = timecode(engagement ? engagement.duration : lastTime());
  hud.scrub.max = engagement ? engagement.duration : lastTime();
  showGaps();
  setPlaying(resume);
  index = -1;
  seek(start);
  syncMountedPanel();
}

function runExperiment(delay = 0) {
  if (!worker) return;
  if (imported) {
    defaultTiming = bundledTiming;
    timing = defaultTiming;
  }
  imported = false;
  syncMountedPanel();
  clearTimeout(runTimer);
  const id = ++runId;
  runTimer = setTimeout(() => worker.postMessage({
    id,
    url: wasmUrl,
    parameters: {
      confidence: benchParams.confidence,
      weight: benchParams.weight,
      occlusionFrames: Math.round(benchParams.occlusion * 20),
    },
  }), delay);
}

if (worker) {
  worker.addEventListener('message', ({ data }) => {
    if (data.id !== runId) return;
    if (data.error) return notify(`Could not load C++ core: ${data.error}`);
    try {
      const sameRun = !imported && replay?.name === data.replay.name;
      loadReplay(data.replay, sameRun ? timestamp : 0, sameRun && playing);
      workerReady = true;
      syncMountedPanel();
      notify('');
    } catch (err) {
      notify(`Could not read experiment results: ${err.message}`);
    }
  });
  worker.addEventListener('error', () => notify('Could not start sensor worker.'));
}

function setMode(value) {
  mode = value;
  for (const btn of viewButtons) btn.setAttribute('aria-pressed', String(btn.dataset.view === mode));
  hud.sensorGuide.hidden = mode !== 'sensor' || drawing;
  scene?.setMode(mode);
  markDirty();
}

function setDrawing(enabled) {
  drawing = enabled;
  if (!scene) return;
  setPlaying(false);
  unmountPanel();
  hud.viewport.classList.toggle('drawing', enabled);
  hud.drawPanel.hidden = !enabled;
  hud.pageTitle.textContent = enabled ? 'PATH EDITOR' : 'FLIGHT LAB';
  if (enabled) {
    hud.targetTag.hidden = true;
    hud.observerTag.hidden = true;
    hud.sensorGuide.hidden = true;
    scene.setMode('draw');
  } else {
    setMode(mode);
  }
}

for (const btn of viewButtons) {
  btn.addEventListener('click', () => {
    setMode(btn.dataset.view);
    if (moreMenu) moreMenu.open = false;
  });
}
hud.play.addEventListener('click', toggle);
get('jump-contact')?.addEventListener('click', () => {
  if (!engagement) return;
  setMode('exterior');
  engagementTime = Math.max(0, (engagement.contactTime ?? engagement.duration) - 0.8);
  setPlaying(true);
  if (moreMenu) moreMenu.open = false;
});
get('new-engagement')?.addEventListener('click', () => {
  spawnEngagement(true);
  if (moreMenu) moreMenu.open = false;
});
hud.scrub.addEventListener('input', () => {
  setPlaying(false);
  autoNextTimer = 0;
  if (engagement) engagementTime = Math.min(engagement.duration, Math.max(0, hud.scrub.valueAsNumber));
  hud.time.textContent = timecode(engagementTime);
  if (replay) seek((engagementTime / Math.max(engagement?.duration || 1, 1)) * lastTime());
  markDirty();
});

document.addEventListener('keydown', (event) => {
  if (event.key === 'Escape') {
    if (mountedPanel) {
      unmountPanel();
      panelToggle.focus();
    }
    if (moreMenu?.open) moreMenu.open = false;
    return;
  }
  if (drawing || event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey ||
      event.target.closest('button, select, input, textarea, a, summary, [contenteditable]')) return;
  if (event.code === 'Space' && !event.repeat) toggle();
  else if (event.code === 'KeyR' && !event.repeat) relaunchEngagement();
  else return;
  event.preventDefault();
});
document.addEventListener('visibilitychange', () => { if (document.hidden) setPlaying(false); });

function animate(now) {
  const delta = Math.min(0.1, (now - prior) / 1000);
  prior = now;
  if (drawing) {
    editor?.tick(delta);
    scene?.frame();
  } else if (engagement) {
    if (playing) {
      const stepDt = delta * Number(hud.speed.value);
      engagementTime = Math.min(engagement.duration, engagementTime + stepDt);
      hud.scrub.value = engagementTime;
      const tc = timecode(engagementTime);
      if (hud.time.textContent !== tc) hud.time.textContent = tc;
      if (replay) seek((engagementTime / Math.max(engagement.duration, 0.01)) * lastTime());
      if (engagement.contactTime !== null && engagementTime >= engagement.contactTime + 1.95) {
        autoNextTimer += delta;
        if (autoNextTimer >= 0.05) spawnEngagement(true);
      } else if (engagementTime >= engagement.duration) {
        spawnEngagement(true);
      }
      needsRender = true;
    }
    if (needsRender) {
      needsRender = false;
      const sample = engagement.sampleAt(engagementTime);
      if (sample) {
        sample.contactTime = engagement.contactTime;
        sample.runEnded = engagementTime >= engagement.duration - 0.05;
        if (scene) {
          const vision = {
            nose: sample.nose,
            angle: sample.angle,
            inside: sample.inside,
            detection: sample.detection,
            age: sample.detectionAgeMs,
            offset: sample.detection ? sample.detection.distanceTo(sample.subject) : null,
          };
          scene.frame(sample, delta, !reducedMotion.matches, vision);
          instruments(sample, vision, mode);
        }
      }
    }
  }
  requestAnimationFrame(animate);
}

try {
  scene = createScene(hud.viewport, markDirty);
  instruments = createInstruments(scene);
} catch (error) {
  console.warn('3D viewport initialization failed', error);
  notify('');
}
editor = bindPathEditor(scene, setDrawing);

try {
  const response = await fetch(`${import.meta.env.BASE_URL}replay/sensor-bench.json`);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  loadReplay(await response.json(), 0, false, true);
  bundledTiming = defaultTiming;
} catch (error) {
  notify(`Could not load default replay: ${error.message}`);
}
spawnEngagement(true);
const initParams = new URLSearchParams(location.search);
if (initParams.has('seed')) launchEngagement(Number(initParams.get('seed')) || 42, false);
if (initParams.has('t') && engagement) {
  engagementTime = Math.min(engagement.duration, Math.max(0, Number(initParams.get('t')) || 0));
  hud.scrub.value = engagementTime;
  hud.time.textContent = timecode(engagementTime);
}
runExperiment();
requestAnimationFrame(animate);
