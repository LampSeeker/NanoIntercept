import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { contactTime, duration, launch, positions } from './exercise.js';
import { addLandscape, createFov, createSkyDome } from './environment.js';
import { noseOffset } from './vision.js';
import { createSketch } from './sketch.js';

const unitBlue = '#5c8cb5';
const unitRed = '#b85454';
const seekerSage = '#5c7e6d';
const alertRed = '#b85454';
const sampleRate = 20;
const TAIL_SAMPLES = 260;

function addGrid(scene) {
  const grid = new T.GridHelper(340, 34, '#222a36', '#151b23');
  grid.position.copy(launch);
  grid.material.transparent = true;
  grid.material.opacity = 0.7;
  grid.material.toneMapped = false;
  grid.material.depthWrite = false;
  scene.add(grid);
  grid.visible = false;
  return { grid };
}

function drone(color, width) {
  const unit = new T.Group();
  const metal = new T.MeshStandardMaterial({ color: 0x6f7c8a, metalness: 0.28, roughness: 0.68 });
  const dark = new T.MeshStandardMaterial({ color: 0x242c37, metalness: 0.2, roughness: 0.75 });
  const trim = new T.MeshBasicMaterial({ color });
  const box = (geo, material, x, y, z) => {
    const mesh = new T.Mesh(geo, material);
    mesh.position.set(x, y, z);
    unit.add(mesh);
    return mesh;
  };
  const profile = new T.Shape()
    .moveTo(-0.51, -0.76).lineTo(0, -1.19).lineTo(0.52, -0.76)
    .lineTo(0.61, 0.53).lineTo(0.44, 0.91).lineTo(-0.44, 0.91)
    .lineTo(-0.61, 0.53).closePath();
  const shell = new T.ExtrudeGeometry(profile, { depth: 0.38, steps: 1, bevelThickness: 0.06, bevelSize: 0.09, bevelSegments: 2 });
  shell.rotateX(Math.PI / 2);
  box(shell, metal, 0, 0.18, 0);
  box(new T.BoxGeometry(0.71, 0.32, 1.35), dark, 0, -0.13, 0.02);
  box(new T.BoxGeometry(0.54, 0.06, 0.44), trim, 0, 0.24, -0.49);
  const rotors = [];
  for (const x of [-1, 1]) {
    for (const z of [-1, 1]) {
      const origin = new T.Vector3(x * 0.3, -0.04, z * 0.35);
      const end = new T.Vector3(x * width, 0.03, z * 0.96);
      const midpoint = origin.clone().lerp(end, 0.5);
      const delta = end.clone().sub(origin);
      const arm = box(new T.BoxGeometry(0.24, 0.18, delta.length()), dark, ...midpoint.toArray());
      arm.quaternion.setFromUnitVectors(new T.Vector3(0, 0, 1), delta.normalize());
      box(new T.CylinderGeometry(0.21, 0.24, 0.24, 16), metal, end.x, 0.12, end.z);
      const rotor = box(new T.BoxGeometry(1.15, 0.036, 0.14), dark, end.x, 0.25, end.z);
      const tip = new T.Mesh(new T.BoxGeometry(0.19, 0.04, 0.15), trim);
      tip.position.x = x * 0.44;
      rotor.add(tip);
      rotors.push(rotor);
    }
  }
  return { unit, rotors };
}

function interceptor() {
  const unit = new T.Group();
  const hull = new T.MeshStandardMaterial({ color: 0x919eab, metalness: 0.32, roughness: 0.56 });
  const aft = new T.MeshStandardMaterial({ color: 0x24313f, metalness: 0.24, roughness: 0.68 });
  const trim = new T.MeshBasicMaterial({ color: unitBlue });
  const profile = [
    [0, -noseOffset], [0.13, -2.87], [0.29, -2.52], [0.43, -1.99],
    [0.49, -1.58], [0.49, 1.66], [0.46, 2.05], [0.35, 2.30], [0, 2.30],
  ].map(([radius, z]) => new T.Vector2(radius, z));
  unit.add(new T.Mesh(new T.LatheGeometry(profile, 24).rotateX(Math.PI / 2), hull));

  const finProfile = new T.Shape()
    .moveTo(0.40, 0.68).lineTo(1.17, 1.55).lineTo(1.11, 2.06)
    .lineTo(0.40, 2.00).closePath();
  const fin = new T.ExtrudeGeometry(finProfile, { depth: 0.07, steps: 1, bevelEnabled: false })
    .translate(0, 0, -0.035).rotateX(Math.PI / 2);
  for (let side = 0; side < 4; side++) {
    const panel = new T.Mesh(fin, aft);
    panel.rotation.z = Math.PI / 4 + side * Math.PI / 2;
    unit.add(panel);
  }
  const collar = (radius, depth, z, material) => {
    const part = new T.Mesh(new T.CylinderGeometry(radius, radius, depth, 28).rotateX(Math.PI / 2), material);
    part.position.z = z;
    unit.add(part);
  };
  collar(0.497, 0.12, -1.45, trim);
  collar(0.5, 0.21, 1.32, aft);
  collar(0.42, 0.28, 2.22, aft);
  return { unit };
}

function createShortTrail(parent, color) {
  const maxVerts = TAIL_SAMPLES + 1;
  const buf = new Float32Array(maxVerts * 3);
  const attr = new T.BufferAttribute(buf, 3);
  attr.setUsage(T.DynamicDrawUsage);
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', attr);
  geometry.setDrawRange(0, 0);
  const material = new T.LineBasicMaterial({
    color,
    transparent: true,
    opacity: 0.9,
    depthWrite: false,
  });
  const line = new T.Line(geometry, material);
  line.frustumCulled = false;
  parent.add(line);
  return { line, buf, attr, pts: [], lastStart: -1, lastEnd: -1 };
}

function updateShortTrail(trail, endSampleIdx) {
  const totalPts = Math.floor(trail.pts.length / 3);
  if (totalPts < 2) {
    trail.line.geometry.setDrawRange(0, 0);
    return;
  }
  const end = Math.min(totalPts - 1, Math.max(1, endSampleIdx));
  const start = Math.max(0, end - TAIL_SAMPLES);
  if (start === trail.lastStart && end === trail.lastEnd) return;
  trail.lastStart = start;
  trail.lastEnd = end;
  const count = end - start + 1;
  const srcStart = start * 3;
  // Zero-allocation in-place buffer copy (no dispose / GPU reallocation per frame).
  for (let i = 0; i < count * 3; i++) {
    trail.buf[i] = trail.pts[srcStart + i];
  }
  trail.attr.needsUpdate = true;
  trail.line.geometry.setDrawRange(0, count);
}

function thinLine(parent, color, opacity, dashed = false) {
  const geo = new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(new Float32Array(6), 3));
  const mat = dashed
    ? new T.LineDashedMaterial({ color, transparent: true, opacity, dashSize: 0.9, gapSize: 0.7, depthWrite: false })
    : new T.LineBasicMaterial({ color, transparent: true, opacity, depthWrite: false });
  const line = new T.Line(geo, mat);
  line.frustumCulled = false;
  parent.add(line);
  return line;
}

function endpoints(line, start, end) {
  const attribute = line.geometry.attributes.position;
  attribute.setXYZ(0, start.x, start.y, start.z);
  attribute.setXYZ(1, end.x, end.y, end.z);
  attribute.needsUpdate = true;
  let length = line.geometry.attributes.lineDistance;
  if (!length) {
    length = new T.BufferAttribute(new Float32Array(2), 1);
    line.geometry.setAttribute('lineDistance', length);
  }
  length.setX(1, start.distanceTo(end));
  length.needsUpdate = true;
}

export function createScene(host, onDirty = () => {}) {
  const scene = new T.Scene();
  scene.background = new T.Color('#080c14');
  scene.fog = new T.FogExp2('#161d28', 0.00028);
  const camera = new T.PerspectiveCamera(43, 1, 0.2, 1200);
  const renderer = new T.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.25));
  renderer.toneMapping = T.NeutralToneMapping;
  host.prepend(renderer.domElement);
  renderer.domElement.setAttribute('aria-label', 'Interactive three-dimensional telemetry viewport');

  scene.add(createSkyDome());
  scene.add(new T.HemisphereLight(0xaab8c8, 0x2c333d, 1.4));
  const sun = new T.DirectionalLight(0xeef2f7, 1.8);
  sun.position.set(-45, 72, -30);
  scene.add(sun);

  const { grid } = addGrid(scene);
  const { field } = addLandscape(scene);

  const observer = interceptor();
  const subject = drone(unitRed, 1.13);
  const engagement = new T.Group();
  scene.add(engagement);
  engagement.add(observer.unit, subject.unit);

  const fov = createFov();
  engagement.add(fov.group);

  // Only 1.6px short trailing tails (no full-sky pipes, no wireframe spheres/boxes/ground rings).
  const defaultObs = [], defaultSub = [];
  for (let i = 0; i <= duration * sampleRate; i++) {
    const p = positions(i / sampleRate);
    defaultObs.push(...p.observer.toArray());
    defaultSub.push(...p.subject.toArray());
  }
  const trails = [
    createShortTrail(engagement, unitBlue),
    createShortTrail(engagement, unitRed),
  ];
  trails[0].pts = defaultObs;
  trails[1].pts = defaultSub;

  const laser = thinLine(engagement, seekerSage, 0.42, true);
  const errorLine = thinLine(engagement, '#7b8a9a', 0.45, true);
  const verticals = [unitBlue, unitRed].map((c) => thinLine(engagement, c, 0.22, true));

  const sketch = createSketch(scene);
  const ray = new T.Raycaster();
  const floor = new T.Plane(new T.Vector3(0, 1, 0));
  const pointer = new T.Vector2();

  const orbit = new OrbitControls(camera, renderer.domElement);
  orbit.enableDamping = true;
  orbit.minDistance = 9;
  orbit.maxDistance = 275;
  orbit.maxPolarAngle = Math.PI * 0.49;

  const chaseOffset = new T.Vector3();
  const side = new T.Vector3();
  const headingAxis = new T.Vector3();
  const up = new T.Vector3(0, 1, 0);
  const back = new T.Vector3(), right = new T.Vector3(), vertical = new T.Vector3();
  const offset = new T.Vector3();
  const opening = new T.Vector3();
  const desired = new T.Vector3();
  const desiredFocus = new T.Vector3();
  const orbitOffset = new T.Vector3(54, 125, 84);
  const direction = new T.Vector3();
  const forward = new T.Vector3(0, 0, -1);
  const projected = new T.Vector3();

  let mode = 'exterior';
  let manual = false;
  let reset = true;
  let options = { paths: true, vector: true, cone: true };
  let previousFrame;
  let currentContact = contactTime;
  let currentObsPts = Math.floor(defaultObs.length / 3);
  let currentDuration = duration;
  let currentMaxRange = 35;
  orbit.addEventListener('start', () => { manual = true; onDirty(); });
  orbit.addEventListener('change', () => onDirty());

  const size = new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = host;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    onDirty();
  });
  size.observe(host);

  function setMode(value) {
    mode = value;
    manual = false;
    reset = true;
    orbit.enabled = mode !== 'sensor';
    observer.unit.visible = orbit.enabled;
    engagement.visible = mode !== 'draw';
    sketch.group.visible = grid.visible = mode === 'draw';
    field.visible = mode !== 'draw';
    if (mode === 'draw') {
      orbit.target.set(0, 8, 0);
      camera.position.set(63, 101, 115);
      orbit.update();
    }
  }

  function pickPoint(clientX, clientY, height) {
    const bounds = renderer.domElement.getBoundingClientRect();
    pointer.set((clientX - bounds.left) / bounds.width * 2 - 1,
      1 - (clientY - bounds.top) / bounds.height * 2);
    camera.updateMatrixWorld();
    ray.setFromCamera(pointer, camera);
    floor.constant = -height;
    const point = ray.ray.intersectPlane(floor, new T.Vector3());
    const valid = point && Math.abs(point.x - launch.x) <= 170 && Math.abs(point.z - launch.z) <= 170;
    return valid ? [Math.round(point.x), height, Math.round(point.z)] : null;
  }

  function render() {
    renderer.render(scene, camera);
  }

  function fitChase(pair, halfFov) {
    back.subVectors(desired, desiredFocus);
    let distance = back.length();
    back.normalize();
    right.crossVectors(up, back).normalize();
    vertical.crossVectors(back, right);
    for (const point of pair) {
      offset.subVectors(point, desiredFocus);
      const x = Math.abs(offset.dot(right));
      const y = offset.dot(vertical);
      const required = Math.max((x + 2.4) / (0.80 * camera.aspect), (Math.abs(y) + 2.4) / (y < 0 ? 0.72 : 0.78));
      distance = Math.max(distance, offset.dot(back) + required / halfFov);
    }
    desired.copy(desiredFocus).addScaledVector(back, distance);
  }

  function setEngagement(eng) {
    if (!eng || !eng.frames.length) return;
    const obsPts = [];
    const subPts = [];
    for (const f of eng.frames) {
      obsPts.push(f.observer.x, f.observer.y, f.observer.z);
      subPts.push(f.subject.x, f.subject.y, f.subject.z);
    }
    trails[0].pts = obsPts;
    trails[1].pts = subPts;
    trails[0].lastStart = trails[1].lastStart = -1;
    trails[0].lastEnd = trails[1].lastEnd = -1;
    currentContact = eng.contactTime ?? eng.duration;
    currentObsPts = eng.frames.length;
    currentDuration = eng.duration;
    if (eng.fovDeg) fov.setFovAngle(eng.fovDeg);
    if (eng.maxVisionRange) currentMaxRange = eng.maxVisionRange;
    reset = true;
    manual = false;
    previousFrame = undefined;
  }

  function frame(sample, delta, smooth, vision) {
    if (mode === 'draw') {
      orbit.update();
      render();
      return;
    }
    observer.unit.position.copy(sample.observer);
    direction.copy(sample.observerVelocity).normalize();
    if (sample.obsQuaternion) {
      observer.unit.quaternion.copy(sample.obsQuaternion);
    } else {
      observer.unit.quaternion.setFromUnitVectors(forward, direction);
    }
    subject.unit.position.copy(sample.subject);
    subject.unit.rotation.y = Math.atan2(-sample.subjectVelocity.x, -sample.subjectVelocity.z);
    if (sample.evading) {
      subject.unit.rotation.z = Math.sin(sample.time * (sample.subjectSnapRate || 8.7)) * 0.85;
      subject.unit.rotation.x = Math.cos(sample.time * 6.5) * 0.35;
    } else {
      subject.unit.rotation.z = Math.sin(sample.time * 0.9) * 0.12;
      subject.unit.rotation.x = 0;
    }
    subject.rotors.forEach((rotor, i) => { rotor.rotation.y = (i % 2 ? -1 : 1) * (sample.time * 29 + i); });

    const frac = Math.min(1, Math.max(0, sample.time / Math.max(currentDuration, 0.01)));
    const segIdx = currentObsPts > 1 ? Math.max(1, Math.floor(frac * (currentObsPts - 1))) : Math.floor(sample.time * sampleRate);
    for (const t of trails) {
      t.line.visible = options.paths;
      if (options.paths) updateShortTrail(t, segIdx);
    }

    const pair = [sample.observer, sample.subject];
    verticals.forEach((line, i) => endpoints(line, pair[i], projected.set(pair[i].x, 0, pair[i].z)));

    const { nose } = vision;
    fov.group.visible = options.cone && mode !== 'sensor';
    fov.group.position.copy(nose);
    if (sample.camQuaternion) {
      fov.group.quaternion.copy(sample.camQuaternion);
    } else {
      fov.group.quaternion.copy(observer.unit.quaternion);
    }
    fov.group.scale.setScalar(currentMaxRange);
    const outOfAngle = sample.inAngle === false;
    fov.tint.set(outOfAngle ? alertRed : seekerSage);

    laser.material.color.set(outOfAngle ? alertRed : seekerSage);
    endpoints(laser, nose, sample.subject);
    laser.visible = options.vector && !sample.confirmed;

    if (vision.detection && options.vector && !sample.confirmed) {
      endpoints(errorLine, sample.subject, vision.detection);
      errorLine.visible = true;
    } else {
      errorLine.visible = false;
    }

    if (!manual && (mode !== 'orbit' || reset)) {
      desiredFocus.copy(sample.observer).lerp(sample.subject, 0.5);
      if (mode === 'sensor') {
        desired.copy(nose);
        desired.y += 0.2;
        desiredFocus.copy(sample.subject);
      } else if (mode === 'orbit') {
        desired.copy(desiredFocus).add(orbitOffset);
      } else {
        const heading = headingAxis.copy(direction).setY(0).normalize();
        side.crossVectors(up, heading);
        chaseOffset.copy(heading).multiplyScalar(-0.81).addScaledVector(side, 0.55);
        chaseOffset.y = 0.55;
        chaseOffset.normalize();
        const pass = T.MathUtils.smoothstep(sample.time, currentContact, currentContact + 1.5);
        desiredFocus.copy(sample.observer).lerp(sample.subject, 0.43 + 0.16 * pass);
        const halfFov = Math.tan(T.MathUtils.degToRad(camera.fov / 2));
        const fit = Math.min(1.65, camera.aspect) * halfFov;
        const distance = Math.max(54, (sample.range * (0.78 + 0.35 * pass) + 14) / fit);
        desired.copy(desiredFocus).addScaledVector(chaseOffset, distance);
        const departure = T.MathUtils.smoothstep(sample.time, 0, 1.5);
        if (departure < 1) {
          const portrait = Math.min(1, camera.aspect);
          desired.lerp(opening.set(-5, 5, 20 / portrait).add(sample.observer), 1 - departure);
          desiredFocus.lerp(opening.set(0, 2.8, -16).add(sample.observer), 1 - departure);
        }
        fitChase(pair, halfFov);
      }
      const hardSeek = previousFrame === undefined || Math.abs(previousFrame - sample.time) > 0.24;
      const blend = !smooth || reset || hardSeek ? 1 : 1 - Math.exp(-9 * delta);
      camera.position.lerp(desired, blend);
      orbit.target.lerp(desiredFocus, blend);
      camera.lookAt(orbit.target);
      reset = false;
    }
    previousFrame = sample.time;
    if (orbit.enabled) orbit.update();
    render();
  }

  function project(point) {
    const w = host.clientWidth, h = host.clientHeight;
    const depth = -projected.copy(point).applyMatrix4(camera.matrixWorldInverse).z;
    const scale = h * camera.projectionMatrix.elements[5] / (2 * Math.max(depth, 0.01));
    projected.copy(point).project(camera);
    const visible = projected.z >= -1 && projected.z <= 1 && Math.abs(projected.x) < 1 && Math.abs(projected.y) < 1;
    return { visible, x: (projected.x + 1) * w / 2, y: (1 - projected.y) * h / 2, scale };
  }

  function heading() {
    camera.getWorldDirection(projected);
    return (T.MathUtils.radToDeg(Math.atan2(projected.x, -projected.z)) + 360) % 360;
  }

  return { setMode, setEngagement, frame, project, heading, pickPoint, sketch, canvas: renderer.domElement, setOptions(value) { options = value; } };
}
