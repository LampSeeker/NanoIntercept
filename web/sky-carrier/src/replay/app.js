import { createScene } from './scene.js';
import { createInstruments } from './instruments.js';
import { readTiming } from './vision.js';
import { bindPathEditor } from './path-editor.js';
import { generateEngagement } from './sim.js';

const get = (id) => document.getElementById(id);
const hud = Object.fromEntries([
  'viewport', 'source', 'sample-rate', 'play', 'back', 'next', 'speed', 'scrub', 'duration', 'time',
  'paths', 'vector', 'cone', 'tracking', 'error-value', 'track-id', 'counts', 'errors',
  'chart', 'chart-max', 'camera-label', 'viewport-frame', 'target-tag', 'observer-tag', 'sensor-guide',
  'view-help', 'events', 'open', 'file', 'notice',
  'confidence', 'weight', 'occlusion', 'confidence-value', 'weight-value', 'occlusion-value',
  'reset-params', 'coverage', 'mean-error',
  'range', 'closing', 'los-rate', 'closest', 'capture-time', 'engagement-status', 'jump-contact',
  'camera-modes', 'radar-overlays', 'draw-panel', 'exercise-telemetry', 'exercise-timeline', 'exercise-tuning',
  'page-title', 'exercise-subtitle',
].map((id) => [id, get(id)]));
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const demoCue = 0;
const viewButtons = [...document.querySelectorAll('[data-view]')];
const cameraNames = { exterior: 'TACTICAL CHASE', orbit: 'TACTICAL ORBIT', sensor: 'SENSOR VIEW' };
const chart = hud.chart.getContext('2d');
let scene;
let replay;
let errors;
let maximumError = 1;
let timestamp = 0;
let playing = false;
let index = -1;
let prior = 0;
let mode = 'exterior';
const sliders = [hud.confidence, hud.weight, hud.occlusion];
const worker = typeof Worker === 'function' && typeof WebAssembly === 'object'
  ? new Worker(new URL('./core-worker.js', import.meta.url), { type: 'module' }) : null;
const wasmUrl = new URL(`${import.meta.env.BASE_URL}replay/core.js`, location.href).href;
let runId = 0;
let runTimer;
let workerReady = false;
let imported = false;
let wasConfirmed;
let drawing = false;
let editor;
let instruments;
let engagement;
let engagementTime = 0;
let autoNextTimer = 0;
let currentSeed = Math.floor(Date.now() % 100000);
const sandbox = {
  guidanceLaw: 'apn',
  navConstant: 4.2,
  fovDeg: 160,
  maxVisionRange: 35,
  evasionG: 3.2,
  targetSpeed: 35,
};
const rate = get('fps'), latency = get('latency');

function launchEngagement(seed, autoPlay = true) {
  currentSeed = seed >>> 0;
  engagement = generateEngagement(currentSeed, timing, sandbox);
  engagementTime = 0;
  autoNextTimer = 0;
  wasConfirmed = undefined;
  scene?.setEngagement(engagement);
  hud.duration.textContent = timecode(engagement.duration);
  hud.scrub.max = engagement.duration;
  hud.scrub.value = 0;
  if (autoPlay) setPlaying(true);
}

function spawnEngagement(autoPlay = true) {
  launchEngagement((currentSeed + 1 + Math.floor(Math.random() * 997)) >>> 0, autoPlay);
}

function relaunchEngagement() {
  launchEngagement(currentSeed, true);
}

let defaultTiming = readTiming({});
let bundledTiming = defaultTiming;
let timing = defaultTiming;

function showTiming(value) {
  timing = value;
  const fps = Number(value.fps.toFixed(2)), ms = Number(value.latency.toFixed(2));
  rate.value = value.fps;
  latency.value = value.latency;
  get('fps-value').textContent = fps + ' FPS';
  get('latency-value').textContent = ms + ' ms';
  get('timing').textContent = ms + 'ms (' + fps + ' FPS)';
  get('timing-kind').textContent = value.source;
  get('timing-source').textContent = {
    SIM: 'Simulated timing. No inference metrics in this replay.',
    FILE: 'Timing from replay metadata.',
    MIXED: 'Partial replay timing. Missing values use simulation defaults.',
    MANUAL: 'Manual simulation timing.',
  }[value.source];
}
for (const slider of [rate, latency]) {
  slider.addEventListener('input', () => {
    showTiming({
      fps: slider === rate ? Math.round(rate.valueAsNumber) : timing.fps,
      latency: slider === latency ? Math.round(latency.valueAsNumber) : timing.latency,
      source: 'MANUAL',
    });
    if (slider === latency) relaunchEngagement();
  });
}
get('reset-timing').addEventListener('click', () => {
  showTiming(defaultTiming);
  sandbox.guidanceLaw = 'apn';
  sandbox.navConstant = 4.2;
  sandbox.fovDeg = 160;
  sandbox.maxVisionRange = 35;
  sandbox.evasionG = 3.2;
  sandbox.targetSpeed = 35;
  syncSandboxUI();
  relaunchEngagement();
});

const lawButtons = [...document.querySelectorAll('#guidance-law-group [data-law]')];
function syncSandboxUI() {
  for (const btn of lawButtons) {
    btn.setAttribute('aria-pressed', String(btn.dataset.law === sandbox.guidanceLaw));
  }
  const setVal = (id, v, txt) => {
    const el = get(id);
    if (el) el.value = v;
    const out = get(id + '-value');
    if (out) out.textContent = txt;
  };
  setVal('nav-n', sandbox.navConstant, sandbox.navConstant.toFixed(1));
  setVal('fov-deg', sandbox.fovDeg, `${Math.round(sandbox.fovDeg)}°`);
  setVal('vision-range', sandbox.maxVisionRange, `${Math.round(sandbox.maxVisionRange)} m`);
  setVal('evasion-g', sandbox.evasionG, `${sandbox.evasionG.toFixed(1)} G`);
  setVal('target-speed', sandbox.targetSpeed, `${Math.round(sandbox.targetSpeed)} m/s`);
}
for (const btn of lawButtons) {
  btn.addEventListener('click', () => {
    sandbox.guidanceLaw = btn.dataset.law;
    syncSandboxUI();
    relaunchEngagement();
  });
}
for (const [id, key] of [
  ['nav-n', 'navConstant'],
  ['fov-deg', 'fovDeg'],
  ['vision-range', 'maxVisionRange'],
  ['evasion-g', 'evasionG'],
  ['target-speed', 'targetSpeed'],
]) {
  get(id)?.addEventListener('input', (e) => {
    sandbox[key] = e.target.valueAsNumber;
    syncSandboxUI();
    relaunchEngagement();
  });
}
get('relaunch-sim')?.addEventListener('click', relaunchEngagement);
get('random-sim')?.addEventListener('click', () => spawnEngagement(true));
syncSandboxUI();
showTiming(defaultTiming);

const toggles = [...document.querySelectorAll('[aria-controls]')];
function openDrawer(active) {
  for (const button of toggles) {
    const open = button === active;
    button.setAttribute('aria-expanded', String(open));
    get(button.getAttribute('aria-controls')).inert = !open;
  }
  if (active === get('bench-toggle')) drawChart();
}
for (const button of toggles) {
  button.addEventListener('click', () => openDrawer(button.getAttribute('aria-expanded') === 'true' ? null : button));
  get(button.getAttribute('aria-controls')).querySelector('.close').addEventListener('click', () => {
    openDrawer(null);
    button.focus();
  });
}
document.addEventListener('keydown', (event) => {
  if (event.key === 'Escape') {
    toggles.find((button) => button.getAttribute('aria-expanded') === 'true')?.focus();
    openDrawer(null);
  }
});

function notify(message) {
  const notice = message || (!scene ? 'WebGL is unavailable. Playback controls and telemetry remain available.' : '');
  hud.notice.hidden = !notice;
  hud.notice.textContent = notice;
}

function validate(data) {
  const vec = (value) => Array.isArray(value) && value.length === 3 && value.every(Number.isFinite);
  const count = (value) => Number.isSafeInteger(value) && value >= 0;
  if (!data || data.version !== 1 || typeof data.name !== 'string' || typeof data.source !== 'string' ||
      !Array.isArray(data.frames) || data.frames.length < 2 ||
      !count(data.crcErrors) || !count(data.lengthErrors)) throw new Error('Expected a version 1 replay file.');
  for (const [i, frame] of data.frames.entries()) {
    if (!frame || !Number.isFinite(frame.t) || (i === 0 ? frame.t !== 0 : frame.t <= data.frames[i - 1].t) ||
        !count(frame.id) || (i && frame.id <= data.frames[i - 1].id) || !count(frame.det) || !count(frame.tracks) ||
        !Number.isSafeInteger(frame.lock) || !vec(frame.truth) || (frame.estimate !== null && !vec(frame.estimate)) ||
        (frame.a !== null && !vec(frame.a)) || (frame.status !== null && !count(frame.status))) {
      throw new Error(`Invalid data at frame ${i + 1}.`);
    }
  }
  return data;
}

function lastTime() { return replay.frames.at(-1).t; }

function timecode(seconds) {
  const tenths = Math.floor(seconds * 10 + 0.00001);
  const minutes = String(Math.floor(tenths / 600)).padStart(2, '0');
  const rest = String(Math.floor(tenths / 10) % 60).padStart(2, '0');
  return `${minutes}:${rest}.${tenths % 10}`;
}

function frameAt(t) {
  let lo = 0;
  let hi = replay.frames.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (replay.frames[mid].t <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

function showGaps() {
  hud.events.replaceChildren();
  let start = null;
  for (const frame of replay.frames) {
    if (!frame.det && start === null) start = frame.t;
    if (frame.det && start !== null) {
      addGap(start, frame.t);
      start = null;
    }
  }
  if (start !== null) addGap(start, lastTime());
  const eventMark = document.createElement('b');
  eventMark.className = 'contact-mark';
  if (engagement?.contactTime) {
    eventMark.style.left = `${(engagement.contactTime / engagement.duration) * 100}%`;
  } else {
    eventMark.style.left = '85%';
  }
  hud.events.append(eventMark);
}

function addGap(start, end) {
  const mark = document.createElement('b');
  mark.style.left = `${start / lastTime() * 100}%`;
  mark.style.width = `${(end - start) / lastTime() * 100}%`;
  hud.events.append(mark);
}

// Keep the benchmark in its own coordinate frame. No synthetic estimate is used to drive the aircraft.
function drawEstimate() {
  const canvas = get('estimate-plot');
  const ctx = canvas.getContext('2d');
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (!ctx || !width || !height) return;
  const dpi = Math.min(devicePixelRatio, 2);
  canvas.width = Math.round(width * dpi);
  canvas.height = Math.round(height * dpi);
  ctx.scale(dpi, dpi);
  const traces = [['truth', '#ff8749'], ['estimate', '#00f0ff']];
  const samples = replay.frames.slice(Math.max(0, index - 60), index + 1);
  const center = replay.frames[index].truth;
  // Plot the last 60 sample intervals in the X/Z plane with equal axis scales.
  let scale = Math.min(width, height) / 2;
  for (const frame of samples) {
    for (const [key] of traces) {
      const p = frame[key];
      if (!p) continue;
      scale = Math.min(scale, (width / 2 - 6) / Math.abs(p[0] - center[0]),
        (height / 2 - 6) / Math.abs(p[2] - center[2]));
    }
  }
  ctx.translate(width/2, height/2);
  ctx.strokeStyle = '#25364c';
  ctx.beginPath();
  ctx.moveTo(0, -height/2); ctx.lineTo(0, height/2);
  ctx.moveTo(-width/2, 0); ctx.lineTo(width/2, 0);
  ctx.stroke();
  for (const [key, color] of traces) {
    let pen = false;
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    for (const frame of samples) {
      const p = frame[key];
      if (!p) { pen = false; continue; }
      const x = (p[0]-center[0])*scale, y = (center[2]-p[2])*scale;
      if (pen) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
      if (frame === samples.at(-1)) ctx.fillRect(x-2.5, y-2.5, 5, 5);
      pen = true;
    }
    ctx.stroke();
  }
}

function drawChart() {
  if (!replay || !chart || index < 0 || hud['exercise-telemetry'].inert) return;
  drawEstimate();
  const { clientWidth: width, clientHeight: height } = hud.chart;
  if (!width || !height) return;
  const dpi = Math.min(devicePixelRatio, 2);
  hud.chart.width = Math.round(width * dpi);
  hud.chart.height = Math.round(height * dpi);
  chart.scale(dpi, dpi);
  const inset = 7;
  const x = (t) => inset + t / lastTime() * (width - inset * 2);
  const y = (error) => height - inset - error / maximumError * (height - inset * 2);
  chart.lineWidth = 1;
  chart.strokeStyle = '#25364c';
  for (const fraction of [0, 0.5, 1]) {
    chart.beginPath();
    chart.moveTo(inset, y(fraction * maximumError));
    chart.lineTo(width - inset, y(fraction * maximumError));
    chart.stroke();
  }
  chart.strokeStyle = '#a7bde3';
  chart.lineWidth = 1.25;
  chart.beginPath();
  let active = false;
  replay.frames.forEach((frame, i) => {
    const value = errors[i];
    if (value === null) {
      active = false;
      return;
    }
    if (active) chart.lineTo(x(frame.t), y(value));
    else chart.moveTo(x(frame.t), y(value));
    active = true;
  });
  chart.stroke();
  chart.strokeStyle = '#00f0ff';
  chart.beginPath();
  const cursor = x(replay.frames[index].t);
  chart.moveTo(cursor, inset);
  chart.lineTo(cursor, height - inset);
  chart.stroke();
  if (errors[index] !== null) {
    chart.fillStyle = '#00f0ff';
    chart.beginPath();
    chart.arc(cursor, y(errors[index]), 2.8, 0, Math.PI * 2);
    chart.fill();
  }
}

function updateHud(frame) {
  const error = errors[index];
  hud['error-value'].textContent = error === null ? '—' : `${error.toFixed(2)} m`;
  hud['track-id'].textContent = frame.lock < 0 ? '—' : `#${frame.lock}`;
  hud.counts.textContent = `${frame.det} / ${frame.tracks}`;
  hud.tracking.textContent = frame.lock < 0 ? 'NO TRACK' : frame.status ? `STATUS ${frame.status}` : 'TRACKING';
  hud.tracking.classList.toggle('is-lost', frame.lock < 0 || Boolean(frame.status));
  hud['viewport-frame'].textContent = `FRAME ${String(frame.id).padStart(3, '0')}`;
  drawChart();
}

function updateEngagement(sample) {
  const set = (id, content) => {
    if (hud[id].textContent !== content) hud[id].textContent = content;
  };
  set('range', `${sample.range.toFixed(2)} m`);
  set('closing', `${sample.closing >= 0 ? '+' : '−'}${Math.abs(sample.closing).toFixed(2)} m/s`);
  set('los-rate', sample.losRate === null ? '—' : `${(sample.losRate * 180 / Math.PI).toFixed(2)} °/s`);
  set('closest', sample.confirmed ? `${sample.closest.toFixed(2)} m` : '—');
  set('capture-time', sample.confirmed && engagement?.contactTime != null ? `${engagement.contactTime.toFixed(2)} s` : '—');
  if (wasConfirmed !== sample.confirmed) {
    wasConfirmed = sample.confirmed;
    set('engagement-status', sample.confirmed ? 'INTERCEPT CONFIRMED' : 'APPROACH');
    hud['engagement-status'].classList.toggle('confirmed', sample.confirmed);
  }
}

function loadReplay(data, start = 0, resume = false, fromFile = false) {
  const validated = validate(data);
  if (fromFile) {
    defaultTiming = readTiming(validated);
    showTiming(defaultTiming);
  }
  const errorSamples = validated.frames.map(({ truth, estimate }) => estimate
    ? Math.hypot(...truth.map((axis, i) => axis - estimate[i])) : null);
  replay = validated;
  errors = errorSamples;
  maximumError = errorSamples.reduce((peak, value) => Math.max(peak, value ?? 0), 0.5);
  hud.source.textContent = replay.source;
  hud['sample-rate'].textContent = `${((replay.frames.length - 1) / lastTime()).toFixed(1).replace(/\.0$/, '')} Hz`;
  hud.duration.textContent = timecode(engagement ? engagement.duration : lastTime());
  hud.errors.textContent = `${replay.crcErrors} / ${replay.lengthErrors}`;
  hud['chart-max'].textContent = `${maximumError.toFixed(2)} m`;
  const samples = errorSamples.filter((value) => value !== null);
  const mean = samples.reduce((sum, value) => sum + value, 0) / samples.length;
  hud.coverage.textContent = `${(samples.length / replay.frames.length * 100).toFixed(1)}%`;
  hud['mean-error'].textContent = samples.length ? `${mean.toFixed(2)} m` : '—';
  hud.scrub.max = engagement ? engagement.duration : lastTime();
  showGaps();
  setPlaying(resume);
  index = -1;
  seek(start);
}

function refreshParameters() {
  hud['confidence-value'].textContent = hud.confidence.valueAsNumber.toFixed(2);
  hud['weight-value'].textContent = `${hud.weight.valueAsNumber.toFixed(1)}×`;
  hud['occlusion-value'].textContent = `${hud.occlusion.valueAsNumber.toFixed(2)} s`;
  for (const slider of sliders) slider.disabled = imported || !workerReady;
  hud['reset-params'].textContent = imported ? 'OPEN BENCH' : 'RESET';
}

function runExperiment(delay = 0) {
  if (!worker) return notify('This browser cannot start the WebAssembly sensor bench.');
  if (imported) {
    defaultTiming = bundledTiming;
    showTiming(defaultTiming);
  }
  imported = false;
  refreshParameters();
  clearTimeout(runTimer);
  const id = ++runId;
  runTimer = setTimeout(() => worker.postMessage({
    id,
    url: wasmUrl,
    parameters: {
      confidence: hud.confidence.valueAsNumber,
      weight: hud.weight.valueAsNumber,
      occlusionFrames: Math.round(hud.occlusion.valueAsNumber * 20),
    },
  }), delay);
}

if (worker) {
  worker.addEventListener('message', ({ data }) => {
    if (data.id !== runId) return;
    if (data.error) return notify(`Could not load the C++ core. ${data.error}`);
    try {
      const sameRun = !imported && replay?.name === data.replay.name;
      loadReplay(data.replay, sameRun ? timestamp : demoCue, sameRun && playing);
      workerReady = true;
      refreshParameters();
      notify('');
    } catch (error) {
      notify(`Could not read experiment results. ${error.message}`);
    }
  });
  worker.addEventListener('error', () => notify('Could not start the sensor worker.'));
}
for (const slider of sliders) slider.addEventListener('input', () => runExperiment(85));
hud['reset-params'].addEventListener('click', () => {
  for (const slider of sliders) slider.value = slider.defaultValue;
  runExperiment();
});

function setPlaying(value) {
  playing = value;
  hud.play.textContent = value ? 'Ⅱ' : '▶';
  hud.play.setAttribute('aria-label', value ? 'Pause' : 'Play');
  hud.play.title = hud.play.getAttribute('aria-label');
}

function seek(value) {
  if (!replay) return;
  timestamp = Math.min(lastTime(), Math.max(0, value));
  hud.scrub.value = timestamp;
  hud.scrub.setAttribute('aria-valuetext', timecode(timestamp));
  const displayTime = timecode(timestamp);
  if (hud.time.textContent !== displayTime) hud.time.textContent = displayTime;
  const nextIndex = frameAt(timestamp);
  if (nextIndex !== index) {
    index = nextIndex;
    updateHud(replay.frames[index]);
  }
}

function toggle() {
  if (!replay) return;
  if (!playing && timestamp >= lastTime()) seek(0);
  setPlaying(!playing);
}

function step(amount) {
  if (!replay) return;
  setPlaying(false);
  seek(replay.frames[Math.max(0, Math.min(index + amount, replay.frames.length - 1))].t);
}

function setMode(value) {
  mode = value;
  for (const button of viewButtons) button.setAttribute('aria-pressed', String(button.dataset.view === mode));
  hud['camera-label'].textContent = cameraNames[mode];
  hud['sensor-guide'].hidden = mode !== 'sensor';
  hud['view-help'].hidden = mode === 'sensor';
  scene?.setMode(mode);
}

function setDrawing(enabled) {
  drawing = enabled;
  setPlaying(false);
  openDrawer(null);
  for (const id of ['camera-modes', 'exercise-timeline']) hud[id].hidden = enabled;
  hud['page-title'].textContent = enabled ? 'PATH EDITOR' : 'FLIGHT LAB';
  hud['draw-panel'].hidden = !enabled;
  hud.viewport.classList.toggle('drawing', enabled);
  if (enabled) {
    for (const id of ['target-tag', 'observer-tag', 'sensor-guide']) hud[id].hidden = true;
    hud['camera-label'].textContent = 'PATH EDITOR';
    hud['viewport-frame'].hidden = true;
    hud['view-help'].hidden = false;
    hud['view-help'].textContent = 'CLICK TO ADD / DRAG TO ORBIT';
    scene.setMode('draw');
  } else {
    hud['viewport-frame'].hidden = false;
    hud['view-help'].textContent = 'DRAG TO ORBIT / SCROLL TO ZOOM';
    setMode(mode);
  }
}

function setOverlays() {
  scene?.setOptions({
    cone: hud.cone.getAttribute('aria-pressed') === 'true',
    paths: hud.paths.getAttribute('aria-pressed') === 'true',
    vector: hud.vector.getAttribute('aria-pressed') === 'true',
  });
}

for (const button of viewButtons) button.addEventListener('click', () => setMode(button.dataset.view));
for (const button of [hud.paths, hud.vector, hud.cone]) {
  button.addEventListener('click', () => {
    button.setAttribute('aria-pressed', String(button.getAttribute('aria-pressed') !== 'true'));
    setOverlays();
  });
}
hud.play.addEventListener('click', toggle);
hud.back.addEventListener('click', () => step(-1));
hud.next.addEventListener('click', () => step(1));
hud['jump-contact'].addEventListener('click', () => {
  if (!engagement) return;
  setMode('exterior');
  engagementTime = Math.max(0, (engagement.contactTime ?? engagement.duration) - 0.8);
  setPlaying(true);
});
get('new-engagement')?.addEventListener('click', () => spawnEngagement(true));
hud.scrub.addEventListener('input', () => {
  setPlaying(false);
  autoNextTimer = 0;
  if (engagement) engagementTime = Math.min(engagement.duration, Math.max(0, hud.scrub.valueAsNumber));
  seek(engagementTime / Math.max(engagement?.duration || 1, 1) * (replay ? lastTime() : 1));
});
hud.open.addEventListener('click', () => hud.file.click());
hud.file.addEventListener('change', async () => {
  const file = hud.file.files[0];
  if (file) {
    try {
      loadReplay(JSON.parse(await file.text()), 0, false, true);
      imported = true;
      ++runId;
      clearTimeout(runTimer);
      refreshParameters();
      notify('');
    } catch (error) {
      notify(`Could not open the replay. ${error.message}`);
    }
  }
  hud.file.value = '';
});
document.addEventListener('keydown', (event) => {
  if (drawing || event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey ||
      event.target.closest('button, select, input, textarea, a, [contenteditable]')) return;
  if (event.code === 'Space' && !event.repeat) toggle();
  else if (event.code === 'KeyR' && !event.repeat) relaunchEngagement();
  else if (event.code === 'ArrowLeft') step(-1);
  else if (event.code === 'ArrowRight') step(1);
  else return;
  event.preventDefault();
});
document.addEventListener('visibilitychange', () => { if (document.hidden) setPlaying(false); });
new ResizeObserver(drawChart).observe(hud.chart);

function animate(now) {
  const delta = Math.min(0.1, (now - prior) / 1000);
  prior = now;
  if (drawing) {
    editor.tick(delta);
    scene.frame();
  } else if (engagement) {
    if (playing) {
      const stepDt = delta * Number(hud.speed.value);
      engagementTime = Math.min(engagement.duration, engagementTime + stepDt);
      hud.scrub.value = engagementTime;
      const tc = timecode(engagementTime);
      if (hud.time.textContent !== tc) hud.time.textContent = tc;
      if (replay) {
        seek(engagementTime / Math.max(engagement.duration, 0.01) * lastTime());
      }
      if (engagement.contactTime !== null && engagementTime >= engagement.contactTime + 1.95) {
        autoNextTimer += delta;
        if (autoNextTimer >= 0.05) {
          spawnEngagement(true);
        }
      } else if (engagementTime >= engagement.duration) {
        spawnEngagement(true);
      }
    }
    const sample = engagement.sampleAt(engagementTime);
    if (sample) {
      sample.contactTime = engagement.contactTime;
      sample.runEnded = engagementTime >= engagement.duration - 0.05;
      updateEngagement(sample);
      if (scene) {
        const vision = {
          nose: sample.nose,
          angle: sample.angle,
          inside: sample.inside,
          detection: sample.detection,
          age: sample.detectionAgeMs,
          offset: sample.detection ? sample.detection.distanceTo(sample.subject) : null,
          state: sample.inAngle === false && sample.inRange
            ? 'OUT OF FOV'
            : sample.inside
              ? 'VISION LOCK'
              : 'INS APPROACH',
        };
        scene.frame(sample, delta, !reducedMotion.matches, vision);
        instruments(sample, vision, mode, timing, sandbox);
      }
    }
  }
  requestAnimationFrame(animate);
}

try {
  scene = createScene(hud.viewport);
  instruments = createInstruments(scene);
} catch (error) {
  console.warn('3D viewport initialization failed', error);
  notify('');
}
editor = bindPathEditor(scene, setDrawing);

try {
  const response = await fetch(`${import.meta.env.BASE_URL}replay/sensor-bench.json`);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  loadReplay(await response.json(), demoCue, false, true);
  bundledTiming = defaultTiming;
} catch (error) {
  notify(`Could not load the default replay. ${error.message}`);
}
spawnEngagement(true);
runExperiment();
requestAnimationFrame(animate);
