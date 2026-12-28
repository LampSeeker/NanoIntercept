import * as T from 'three';
import { buildFlights, createState, createTrack, DURATION, HZ, record, sample } from './flights.js';
import { heightAt } from './ground.js';

const STEP = 1 / 120; // matches cessna.js, which loads on demand
import { createQuality } from './quality.js';
import { createAircraft, createScene, createTrail, extendTrail, trailUniforms } from './scene.js';

const $ = (id) => document.getElementById(id);
const canvas = $('view');
const { renderer, scene, camera, composer, occlusion, updateForest, updateShadow } = createScene(canvas);
const { flights, events } = buildFlights();
const TOWER = new T.Vector3(-150, 0, 420);
TOWER.y = heightAt(TOWER.x, TOWER.z) + 14;
const HELP = {
  chase: '드래그: 시점 회전 · 휠: 거리 · [ ]: 기체 변경 · Space: 재생 · ← →: 5초 이동',
  orbit: '드래그: 기체 주위 회전 · 휠: 거리 · [ ]: 기체 변경 · Space: 재생 · ← →: 5초 이동',
  fpv: '기체에 달린 카메라 시점 · [ ]: 기체 변경 · Space: 재생 · ← →: 5초 이동',
  free: 'WASD: 이동 · Q E: 하강/상승 · Shift: 빠르게 · 드래그: 둘러보기 · 휠: 이동 속도',
  tower: '활주로 옆에서 선택한 기체를 따라봅니다 · 휠: 확대',
};

const FLY_HELP = 'W S: 기수 내림/올림 · A D: 좌우 회전 · Q E: 방향타 · Shift: 가속 · Ctrl 또는 Z: 감속 · 누르는 동안 계속 돕니다';
const DRONE_HELP = 'W S: 앞/뒤로 기울이기 · A D: 좌우 롤 · Q E: 좌우 회전 · Shift Ctrl(Z): 스로틀 · 키를 놓아도 기울기가 유지됩니다(아크로 모드)';

let now = 8, playing = true, rate = 1, mode = 'chase', selected, showLabels = true, showTrails = true;
const views = { chase: { yaw: 0, pitch: .16, zoom: 3.6 }, orbit: { yaw: .9, pitch: .22, zoom: 3.2 } };
const look = { yaw: 0, pitch: 0, speed: 250 };
let towerFov = 14, heading = 0;
const keys = new Set();
let pilot, craft, live = false, steps = 0, pending = 0;

function addFlight(flight) {
  flight.state ??= createState();
  flight.mesh = createAircraft(flight.model, flight.color);
  flight.trail = createTrail(flight.track, flight.color);
  flight.trail.visible = showTrails;
  scene.add(flight.mesh, flight.trail);

  flight.label = document.createElement('button');
  flight.label.style.setProperty('--c', flight.color);
  flight.label.tabIndex = -1; // the roster offers the same action to the keyboard
  flight.label.onclick = () => select(flight);
  $('labels').append(flight.label);
  flight.leader = document.createElementNS('http://www.w3.org/2000/svg', 'path');
  $('leaders').append(flight.leader);
  flight.item = document.createElement('button');
  flight.item.style.setProperty('--c', flight.color);
  flight.item.append(document.createElement('i'), flight.name);
  flight.item.onclick = () => select(flight);
  $('roster').append(flight.item);
}
flights.forEach(addFlight);

function select(flight) {
  selected = flight;
  for (const f of flights) {
    f.item.setAttribute('aria-current', f === flight);
    f.label.classList.toggle('selected', f === flight);
    f.trail.material.uniforms.width.value = f === flight ? 7 : 4.5;
  }
  update(flight);
  heading = headingOf(flight);
  labelClock = 0;
}

function update(flight) {
  if (!live || flight !== pilot) sample(flight.track, now, flight.state);
}

function headingOf(flight) {
  const d = new T.Vector3(0, 0, -1).applyQuaternion(flight.state.rotation);
  return Math.hypot(d.x, d.z) < .3 ? heading : Math.atan2(d.x, d.z); // keep the view steady in a vertical climb
}

function setMode(next) {
  if (next === 'free') {
    const e = new T.Euler().setFromQuaternion(camera.quaternion, 'YXZ');
    look.yaw = e.y; look.pitch = e.x;
  }
  mode = next;
  for (const b of $('cameras').children) b.setAttribute('aria-pressed', b.dataset.camera === mode);
  $('help').textContent = live && mode !== 'free' ? craft.help : HELP[mode];
}

function setPlaying(value) {
  if (value && now >= DURATION) now = 0;
  playing = value;
  $('play').textContent = playing ? '❚❚' : '▶';
  $('play').setAttribute('aria-label', playing ? '일시정지' : '재생');
}
const seek = (t) => { now = T.MathUtils.clamp(t, 0, DURATION); };
const clock = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;

$('scrub').max = DURATION;
$('scrub').oninput = (e) => seek(+e.target.value);
$('speed').onchange = (e) => { rate = +e.target.value; };
$('play').onclick = () => setPlaying(!playing);
for (const b of $('cameras').children) b.onclick = () => setMode(b.dataset.camera);
for (const event of events) {
  const b = document.createElement('button');
  b.textContent = event.name;
  b.style.left = `${100 * event.t / DURATION}%`;
  b.classList.toggle('late', event.t > DURATION * .9);
  b.onclick = () => { seek(event.t - 2); setPlaying(true); };
  $('events').append(b);
}
const pressed = (button, value) => button.setAttribute('aria-pressed', value);
$('show-trails').onclick = (e) => {
  showTrails = !showTrails;
  for (const f of flights) f.trail.visible = showTrails;
  pressed(e.target, showTrails);
};
$('show-labels').onclick = (e) => pressed(e.target, showLabels = !showLabels);
function toggleUi() {
  const clean = document.body.classList.toggle('clean');
  pressed($('show-ui'), !clean);
  $('show-ui').textContent = clean ? 'UI 표시 (H)' : '화면 정리';
}
$('show-ui').onclick = toggleUi;

canvas.onpointerdown = (e) => { canvas.setPointerCapture(e.pointerId); document.activeElement?.blur(); };
canvas.onpointermove = (e) => {
  if (!canvas.hasPointerCapture(e.pointerId)) return;
  const dx = e.movementX * .0045, dy = e.movementY * .0045;
  if (mode === 'free') {
    look.yaw += dx * .7;
    look.pitch = T.MathUtils.clamp(look.pitch + dy * .7, -1.5, 1.5);
  } else if (views[mode]) {
    views[mode].yaw -= dx;
    views[mode].pitch = T.MathUtils.clamp(views[mode].pitch + dy, -1.4, 1.4);
  }
};
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const k = Math.exp(e.deltaY * .001);
  if (mode === 'free') look.speed = T.MathUtils.clamp(look.speed / k, 20, 3000);
  else if (mode === 'tower') towerFov = T.MathUtils.clamp(towerFov * k, 1.5, 60);
  else if (views[mode]) views[mode].zoom = T.MathUtils.clamp(views[mode].zoom * k, 1.1, 300);
}, { passive: false });

const FLIGHT_KEYS = /^(Key[WASDQEZ]|Shift|Control)/;
addEventListener('keydown', (e) => {
  if (e.target.matches('input, select') || e.metaKey || e.altKey) return;
  // Ctrl slows the aircraft, so Ctrl+S, Ctrl+D and the like must not reach the browser in flight.
  if (live && FLIGHT_KEYS.test(e.code)) e.preventDefault();
  else if (e.ctrlKey) return;
  keys.add(e.code);
  const step = { BracketLeft: -1, BracketRight: 1 }[e.code], cameraKey = $('cameras').children[e.code.match(/^(?:Digit|Numpad)(\d)$/)?.[1] - 1];
  if (e.code === 'Space' && !e.target.matches('button')) { e.preventDefault(); setPlaying(!playing); }
  else if (live && e.code.startsWith('Arrow')) e.preventDefault();
  else if (e.code === 'ArrowLeft') seek(now - 5);
  else if (e.code === 'ArrowRight') seek(now + 5);
  else if (e.code === 'KeyH') toggleUi();
  else if (step) select(flights[(flights.indexOf(selected) + step + flights.length) % flights.length]);
  else if (cameraKey) setMode(cameraKey.dataset.camera);
});
addEventListener('keyup', (e) => keys.delete(e.code));
addEventListener('blur', () => keys.clear());
// Browsers do not let a page block Ctrl+W, so ask before the tab closes in flight.
addEventListener('beforeunload', (e) => { if (live) e.preventDefault(); });

function setLive(value) {
  live = value;
  for (const control of [$('scrub'), $('speed'), ...$('events').children]) control.disabled = live;
  document.body.classList.toggle('live', live);
  $('fly').textContent = live ? '조종 끝내기' : '세스나 조종';
  $('fly-drone').hidden = live;
  setMode(mode);
}

const CRAFT = {
  cessna: {
    load: () => import('./load-cessna.js').then((m) => m.loadCessna()), view: 'chase', help: FLY_HELP,
    start: { position: [-2600, 600, 260], heading: 92, knots: 105 },
    flight: { name: '내 세스나 172', model: 'light', color: '#d58cff' },
  },
  drone: {
    load: () => import('./drone.js').then((m) => m.createDrone()), view: 'fpv', help: DRONE_HELP,
    start: { position: [-500, 5, 0], heading: 90 },
    flight: { name: 'FPV 드론', model: 'drone', color: '#ff5ad1', cameraTilt: 25 },
  },
};

function removeFlight(flight) {
  scene.remove(flight.mesh, flight.trail);
  for (const object of [flight.mesh, flight.trail]) object.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); });
  for (const element of [flight.label, flight.leader, flight.item]) element.remove();
  flights.splice(flights.indexOf(flight), 1);
}

async function startFlight(kind) {
  craft = CRAFT[kind];
  $('notice').textContent = '불러오는 중…';
  $('fly').disabled = $('fly-drone').disabled = true;
  try {
    craft.sim ??= await craft.load();
    craft.sim.reset(craft.start);
  } catch (error) {
    console.error(error);
    $('notice').textContent = '비행 엔진을 불러오지 못했습니다. 새로고침한 뒤 다시 시도해 주세요.';
    return;
  } finally {
    $('fly').disabled = $('fly-drone').disabled = false;
  }
  $('notice').textContent = '';
  if (pilot) removeFlight(pilot);
  pilot = { id: 'pilot', ...craft.flight, state: craft.sim.state, track: createTrack() };
  pilot.track.last = 0;
  flights.push(pilot);
  addFlight(pilot);
  steps = pending = now = 0;
  record(pilot.track, 0, pilot.state);
  extendTrail(pilot.trail, pilot.track, 0);
  setLive(true);
  setMode(craft.view);
  select(pilot);
  setPlaying(true);
  document.activeElement?.blur();
}

function endFlight(reason) {
  if (pilot.track.last < 2) return;
  pilot.state = createState();
  setLive(false);
  setPlaying(false);
  $('notice').textContent = `${reason} 조종 버튼을 누르면 새로 시작합니다.`;
}
$('fly').onclick = () => live ? endFlight('조종을 마쳤습니다.') : startFlight('cessna');
$('fly-drone').onclick = () => startFlight('drone');
for (const b of $('pad').children) {
  b.onpointerdown = (e) => { b.setPointerCapture(e.pointerId); keys.add(b.dataset.key); };
  b.onpointerup = b.onpointercancel = () => keys.delete(b.dataset.key);
}

const axis = (plus, minus) => keys.has(plus) - keys.has(minus);
function fly(dt) {
  const held = (...codes) => mode !== 'free' && codes.some((code) => keys.has(code)); // these keys move the free camera
  const input = {
    pitch: held('KeyS') - held('KeyW'), roll: held('KeyD') - held('KeyA'), yaw: held('KeyE') - held('KeyQ'),
    throttle: held('ShiftLeft', 'ShiftRight') - held('ControlLeft', 'ControlRight', 'KeyZ'),
  };
  for (pending += dt; pending >= STEP; pending -= STEP) {
    craft.sim.step(input);
    if (++steps % (1 / STEP / HZ) === 0) {
      const i = steps * STEP * HZ;
      record(pilot.track, Math.round(i), pilot.state);
      extendTrail(pilot.trail, pilot.track, Math.round(i));
    }
    now = steps * STEP;
    if (pilot.state.crashed) return endFlight('지면에 닿아 비행이 끝났습니다.');
    if (now >= DURATION) return endFlight('기록 시간 4분이 끝났습니다.');
  }
  $('cockpit').textContent = craft.sim.readout();
}

const move = new T.Vector3(), X = new T.Vector3(1, 0, 0), TILT = new T.Quaternion();
function updateCamera(dt) {
  const p = selected.mesh.position;
  let fov = 55;
  if (mode === 'free') {
    camera.rotation.set(look.pitch, look.yaw, 0, 'YXZ');
    move.set(axis('KeyD', 'KeyA'), 0, axis('KeyS', 'KeyW')).applyQuaternion(camera.quaternion);
    move.y += axis('KeyE', 'KeyQ');
    const fast = keys.has('ShiftLeft') || keys.has('ShiftRight') ? 5 : 1;
    camera.position.addScaledVector(move, look.speed * fast * dt);
  } else if (mode === 'fpv') {
    camera.position.copy(p);
    camera.quaternion.copy(selected.state.rotation).multiply(TILT.setFromAxisAngle(X, (selected.cameraTilt ?? 0) * Math.PI / 180));
    fov = 85;
  } else if (mode === 'tower') {
    camera.position.copy(TOWER);
    camera.lookAt(p);
    fov = towerFov;
  } else {
    const view = views[mode], distance = view.zoom * selected.mesh.userData.size;
    const target = headingOf(selected);
    const turn = Math.atan2(Math.sin(target - heading), Math.cos(target - heading));
    heading += turn * (1 - Math.exp(-dt * 2 * Math.max(1, rate)));
    const yaw = view.yaw + (mode === 'chase' ? heading + Math.PI : 0);
    camera.position.set(Math.sin(yaw) * Math.cos(view.pitch), Math.sin(view.pitch), Math.cos(yaw) * Math.cos(view.pitch))
      .multiplyScalar(distance).add(p);
  }
  if (mode !== 'fpv') camera.position.y = Math.max(camera.position.y, heightAt(camera.position.x, camera.position.z) + Math.min(4, selected.mesh.userData.size));
  if (views[mode]) camera.lookAt(p);
  // Small aircraft need a closer near plane, which costs depth precision far away.
  const near = selected.model === 'drone' && mode !== 'tower' ? .3 : 2;
  if (camera.fov !== fov || camera.near !== near) { camera.fov = fov; camera.near = near; camera.updateProjectionMatrix(); }
  camera.updateMatrixWorld();
}

// Shadows surround the selected aircraft, or the ground ahead when the camera flies on its own.
// The area grows with altitude to keep reaching the ground.
const focus = new T.Vector3();
function aimShadow() {
  const p = selected.mesh.position, alone = mode === 'free' || mode === 'fpv';
  if (alone) camera.getWorldDirection(focus).setY(0).normalize().multiplyScalar(200).add(camera.position);
  else focus.copy(p);
  const ground = heightAt(focus.x, focus.z), radius = (alone ? 300 : 18 * camera.position.distanceTo(p)) + 4 * (focus.y - ground);
  if (alone) focus.y = ground;
  // Resize in 25 % steps: a size that changes every frame would make shadow edges crawl.
  updateShadow(focus, 80 * 1.25 ** Math.round(Math.log(T.MathUtils.clamp(radius, 80, 1500) / 80) / Math.log(1.25)));
}

const km = (m) => m < 1000 ? `${m.toFixed(0)} m` : `${(m / 1000).toFixed(1)} km`;
function describe(flight) {
  const s = flight.state, lines = [flight.name, `${(s.speed * 3.6).toFixed(0)} km/h`];
  if (flight === selected) {
    lines.push(`M: ${s.mach.toFixed(2)}`, `거리: ${km(flight.away)}`, `이동 거리: ${km(s.distance)}`,
      `비행시간: ${now.toFixed(1)} 초`, `하중: ${s.load.toFixed(1)} G`, `상승률: ${s.climb.toFixed(0)} m/s`);
  } else lines.push(`${s.climb.toFixed(0)} m/s`, km(flight.away));
  return [...lines, `ALT: ${s.position.y.toFixed(0)} m`].join('\n');
}

let labelClock = 0;
const screen = new T.Vector3();
function updateLabels(dt) {
  const refresh = (labelClock -= dt) <= 0;
  if (refresh) labelClock = .1;
  const placed = [];
  for (const f of flights) f.away = camera.position.distanceTo(f.state.position);
  const order = [...flights].sort((a, b) => (b === selected) - (a === selected) || a.away - b.away);
  for (const f of order) {
    screen.copy(f.state.position).project(camera);
    const visible = showLabels && !(mode === 'fpv' && f === selected) && screen.z < 1 && Math.abs(screen.x) < 1.05 && Math.abs(screen.y) < 1.05;
    f.label.hidden = !visible;
    f.leader.style.display = visible ? '' : 'none';
    if (!visible) { f.lift = undefined; continue; }
    if (refresh || !f.width) {
      f.label.textContent = describe(f);
      f.width = f.label.offsetWidth;
      f.height = f.label.offsetHeight;
    }
    const x = (screen.x + 1) * innerWidth / 2, y = (1 - screen.y) * innerHeight / 2;
    // Clear the aircraft itself, then stack on top of labels that already hold the spot.
    const radius = f.mesh.userData.size / 2 / (f.away * trailUniforms.pixel.value);
    let top = y - f.height - Math.min(160, radius + 24);
    for (const o of placed.sort((a, b) => b.top - a.top)) {
      if (Math.abs(o.x - x) < (o.width + f.width) / 2 + 3 && top < o.top + o.height && top + f.height > o.top) top = o.top - f.height - 3;
    }
    if (top < 4) { // no room above: stack below the aircraft instead
      top = y + Math.min(160, radius + 24);
      for (const o of placed.sort((a, b) => a.top - b.top)) {
        if (Math.abs(o.x - x) < (o.width + f.width) / 2 + 3 && top < o.top + o.height && top + f.height > o.top) top = o.top + o.height + 3;
      }
    }
    placed.push({ x, top, width: f.width, height: f.height });
    const lift = y - top;
    f.lift = f.lift === undefined ? lift : f.lift + (lift - f.lift) * (1 - Math.exp(-dt * 9));
    const drawn = Math.max(4, y - f.lift);
    f.label.style.transform = `translate(${(x - f.width / 2).toFixed(1)}px, ${drawn.toFixed(1)}px)`;
    const from = drawn > y ? drawn : drawn + f.height, bend = (y - from) * .5;
    f.leader.setAttribute('d', `M${x} ${from} C${x} ${from + bend} ${x} ${y - bend} ${x} ${y}`);
    f.leader.setAttribute('stroke', f === selected ? '#ffe92e' : f.color);
  }
}

const nextQuality = createQuality();
let quality = 1;
function resize() {
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2) * quality); // full resolution until frames run late
  composer.setSize(innerWidth, innerHeight, false);
  occlusion.enabled = quality === 1; // the first thing to go when frames run late
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);

let last;
function frame(ms) {
  const interval = ms - (last ?? ms), dt = Math.min(.1, interval / 1000);
  if (quality !== (quality = nextQuality(interval))) resize();
  last = ms;
  if (live) {
    if (playing) fly(dt);
  } else if (playing) {
    seek(now + dt * rate);
    if (now >= DURATION) setPlaying(false);
  }
  for (const f of flights) {
    update(f);
    f.mesh.position.copy(f.state.position);
    // The simulation advances in fixed steps, so carry the remainder forward to keep motion smooth.
    if (live && f === pilot) f.mesh.position.addScaledVector(f.state.velocity, pending);
    f.mesh.quaternion.copy(f.state.rotation);
    f.mesh.userData.strobe.visible = (now + flights.indexOf(f) * .17) % 1.1 < .08;
  }
  for (const f of flights) f.mesh.visible = mode !== 'fpv' || f !== selected;
  updateCamera(dt);
  trailUniforms.now.value = now;
  trailUniforms.pixel.value = 2 * Math.tan(camera.fov * Math.PI / 360) / innerHeight;
  updateForest(camera);
  aimShadow();
  updateLabels(dt);
  $('scrub').value = now;
  $('time').textContent = `${clock(now)} / ${clock(DURATION)}`;
  composer.render(dt);
}

resize();
select(flights[0]);
setMode('chase');
setPlaying(true);
renderer.setAnimationLoop(frame);
