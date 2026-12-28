import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { contactTime, duration, launch, positions, stagingCue } from './exercise.js';
import { addLandscape, createFov, createSkyDome } from './environment.js';
import { noseOffset } from './vision.js';
import { createSketch } from './sketch.js';

const skyHorizon = '#161e1b';
const cyan = '#00D8FF';
const targetRed = '#FF2A2A';
const seekerGreen = '#32ff64';
const alertRed = '#ff3b30';
const sampleRate = 20;

function addGrid(scene) {
  const grid = new T.GridHelper(340, 34, '#1E293B', '#0F172A');
  const center = launch;
  grid.position.copy(center);
  grid.material.transparent = true;
  grid.material.opacity = 0.93;
  grid.material.toneMapped = false;
  grid.material.depthWrite = false;
  scene.add(grid);
  grid.visible = false;

  const labels = new T.Group();
  scene.add(labels);
  const label = (radius) => {
    const canvas = document.createElement('canvas');
    canvas.width = 256;
    canvas.height = 64;
    const ctx = canvas.getContext('2d');
    ctx.font = '30px monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#93afc9';
    ctx.fillText(`${radius} m`, 128, 32);
    const texture = new T.CanvasTexture(canvas);
    texture.colorSpace = T.SRGBColorSpace;
    const caption = new T.Sprite(new T.SpriteMaterial({ map: texture, depthWrite: false }));
    caption.scale.set(19, 4.75, 1);
    const angle = -Math.PI * 0.27;
    caption.position.set(center.x + radius * Math.cos(angle), 1.3, center.z + radius * Math.sin(angle));
    labels.add(caption);
  };
  for (const radius of [25, 50, 100, 150]) {
    const loop = Array.from({ length: 192 }, (_, index) => {
      const angle = index / 192 * Math.PI * 2;
      return new T.Vector3(center.x + Math.cos(angle) * radius, 0.035, center.z + Math.sin(angle) * radius);
    });
    scene.add(new T.LineLoop(new T.BufferGeometry().setFromPoints(loop),
      new T.LineBasicMaterial({ color: '#557392', transparent: true, opacity: 0.53, depthWrite: false })));
    label(radius);
  }
  labels.visible = false;
  return { grid, labels };
}

function drone(color, width) {
  const unit = new T.Group();
  const metal = new T.MeshStandardMaterial({ color: 0x748597, metalness: 0.32, roughness: 0.64 });
  const dark = new T.MeshStandardMaterial({ color: 0x273241, metalness: 0.22, roughness: 0.72 });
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
  const hull = new T.MeshStandardMaterial({ color: 0x9faec0, metalness: 0.38, roughness: 0.51 });
  const aft = new T.MeshStandardMaterial({ color: 0x263849, metalness: 0.28, roughness: 0.66 });
  const trim = new T.MeshBasicMaterial({ color: cyan });
  const profile = [
    [0, -noseOffset], [0.13, -2.87], [0.29, -2.52], [0.43, -1.99],
    [0.49, -1.58], [0.49, 1.66], [0.46, 2.05], [0.35, 2.30], [0, 2.30],
  ].map(([radius, z]) => new T.Vector2(radius, z));
  const shell = new T.LatheGeometry(profile, 24).rotateX(Math.PI / 2);
  unit.add(new T.Mesh(shell, hull));

  const finProfile = new T.Shape()
    .moveTo(0.40, 0.68).lineTo(1.17, 1.55).lineTo(1.11, 2.06)
    .lineTo(0.40, 2.00).closePath();
  const fin = new T.ExtrudeGeometry(finProfile, {
    depth: 0.07, steps: 1, bevelEnabled: false,
  }).translate(0, 0, -0.035).rotateX(Math.PI / 2);
  for (let side = 0; side < 4; side++) {
    const panel = new T.Mesh(fin, aft);
    panel.rotation.z = Math.PI / 4 + side * Math.PI / 2;
    unit.add(panel);
  }
  const band = new T.Mesh(new T.CylinderGeometry(0.497, 0.497, 0.14, 24).rotateX(Math.PI / 2), trim);
  band.position.z = -1.45;
  unit.add(band);
  const collar = (radius, depth, z, material) => {
    const part = new T.Mesh(new T.CylinderGeometry(radius, radius, depth, 32).rotateX(Math.PI / 2), material);
    part.position.z = z;
    unit.add(part);
  };
  collar(.5, .21, 1.32, aft);
  collar(.502, .04, 1.13, trim);
  collar(.498, .04, -.98, aft);
  collar(.498, .025, -.83, aft);
  collar(.42, .28, 2.22, aft);
  collar(.31, .02, 2.37, trim);
  collar(.24, .025, 2.38, new T.MeshBasicMaterial({ color: new T.Color('#bcffff').multiplyScalar(3) }));
  return { unit };
}

function path(scene, name, color, dashed) {
  const points = [];
  for (let i = 0; i <= duration * sampleRate; i++) {
    points.push(...positions(i / sampleRate)[name].toArray());
  }
  const create = (active) => {
    const geometry = new LineGeometry().setPositions(points);
    const material = new LineMaterial({
      color,
      linewidth: active ? 5.5 : 2.0,
      dashed: false,
      transparent: true,
      opacity: active ? 0.96 : 0.28,
      depthWrite: false,
    });
    material.resolution.set(window.innerWidth, window.innerHeight);
    if (active) material.color.multiplyScalar(dashed ? 1.15 : 1.08);
    const line = new Line2(geometry, material).computeLineDistances();
    scene.add(line);
    return line;
  };
  return { active: create(true), full: create(false) };
}

function setTrackPoints(track, ptsFlat) {
  if (!ptsFlat || ptsFlat.length < 6) return;
  for (const line of [track.active, track.full]) {
    line.geometry.dispose();
    line.geometry = new LineGeometry().setPositions(ptsFlat);
    line.computeLineDistances();
  }
}

function dashedLine(scene, color, opacity, dashSize, gapSize) {
  const geo = new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(new Float32Array(6), 3));
  const material = new T.LineDashedMaterial({ color, transparent: true, opacity, dashSize, gapSize, depthWrite: false });
  const line = new T.Line(geo, material);
  line.frustumCulled = false;
  scene.add(line);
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

export function createScene(host) {
  const scene = new T.Scene();
  scene.background = new T.Color('#0a1a3f');
  // 90% reduced fog so ground and horizon stay crisp and high-contrast.
  scene.fog = new T.FogExp2('#1f4354', 0.00022);
  const camera = new T.PerspectiveCamera(43, 1, 0.2, 1200);
  const renderer = new T.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
  renderer.toneMapping = T.NeutralToneMapping;
  host.prepend(renderer.domElement);
  renderer.domElement.setAttribute('aria-label', 'Interactive three-dimensional radar exercise');

  let composer;
  if (renderer.extensions.has('EXT_color_buffer_float')) {
    const target = new T.WebGLRenderTarget(1, 1, {
      type: T.HalfFloatType, samples: Math.min(4, renderer.capabilities.maxSamples || 0),
    });
    composer = new EffectComposer(renderer, target);
    composer.addPass(new RenderPass(scene, camera));
    // Subtle bloom so trails and green seeker cone glow cleanly without washing out the blue sky.
    composer.addPass(new UnrealBloomPass(new T.Vector2(1, 1), 0.14, 0.25, 1.15));
    composer.addPass(new OutputPass());
  }

  scene.add(createSkyDome());
  scene.add(new T.HemisphereLight(0xbbe4ff, 0x3b4a44, 1.55));
  const sun = new T.DirectionalLight(0xfff6e5, 2.2);
  sun.position.set(-45, 72, -30);
  const rim = new T.DirectionalLight(0x7cc8ff, 0.85);
  rim.position.set(28, 18, 42);
  scene.add(sun, rim);
  const { grid, labels } = addGrid(scene);
  const { field, particles } = addLandscape(scene);

  const observer = interceptor();
  const subject = drone(targetRed, 1.13);
  const engagement = new T.Group();
  scene.add(engagement);
  engagement.add(observer.unit, subject.unit);
  const origin = new T.Group();
  origin.position.copy(launch);
  origin.position.y += 0.08;
  for (const radius of [2.7, 3.2, 5]) {
    const ring = new T.RingGeometry(radius - .04, radius, 96).rotateX(-Math.PI / 2);
    origin.add(new T.Mesh(ring, new T.MeshBasicMaterial({
      color: cyan, side: T.DoubleSide, transparent: true, opacity: radius === 3.2 ? .72 : .24, depthWrite: false,
    })));
  }
  engagement.add(origin);
  const fov = createFov();
  const truthBox = new T.LineSegments(new T.EdgesGeometry(new T.BoxGeometry(3.6, 1.35, 3.25)),
    new T.LineBasicMaterial({ color: targetRed, transparent: true, opacity: .75 }));
  subject.unit.add(truthBox);
  engagement.add(fov.group);
  const tracks = [path(engagement, 'observer', cyan, false), path(engagement, 'subject', targetRed, true)];
  const laser = dashedLine(engagement, new T.Color(seekerGreen), 0.72, 0.8, 0.6);
  const errorLine = dashedLine(engagement, new T.Color('#ffe030'), 0.85, 0.45, 0.35);
  const verticals = [cyan, targetRed].map((color) => dashedLine(engagement, color, 0.35, 1.4, 1.2));
  const cueMaterial = new T.LineBasicMaterial({ color: new T.Color('#d0e6ff').multiplyScalar(1.6), transparent: true, opacity: 0.84 });
  const cue = new T.LineSegments(new T.EdgesGeometry(new T.OctahedronGeometry(.58)), cueMaterial);
  cue.position.copy(stagingCue);
  engagement.add(cue);
  const pulse = new T.Mesh(new T.SphereGeometry(1, 15, 9), new T.MeshBasicMaterial({
    color: cyan, wireframe: true, transparent: true, depthWrite: false,
  }));
  pulse.position.copy(positions(contactTime).subject);
  engagement.add(pulse);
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

  const direction = new T.Vector3();
  const forward = new T.Vector3(0, 0, -1);
  const projected = new T.Vector3();
  let mode = 'exterior';
  let manual = false;
  let reset = true;
  let options = { paths: true, vector: true, cone: true };
  let previousFrame;
  let currentContact = contactTime;
  let currentObsPts = 0;
  let currentDuration = duration;
  let currentMaxRange = 35;
  orbit.addEventListener('start', () => { manual = true; });

  const size = new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = host;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    composer?.setSize(w, h);
    for (const { active, full } of tracks) {
      active.material.resolution.set(w, h);
      full.material.resolution.set(w, h);
    }
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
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
    field.visible = particles.visible = mode !== 'draw';
    labels.visible = mode === 'draw' || mode === 'orbit';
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
    if (composer) composer.render();
    else renderer.render(scene, camera);
  }

  function fitChase(pair, halfFov) {
    back.subVectors(desired, desiredFocus);
    let distance = back.length();
    back.normalize();
    right.crossVectors(up, back).normalize();
    vertical.crossVectors(back, right);
    // Reserve room above the playback rail and below the heading tape at every turn.
    for (const point of pair) {
      offset.subVectors(point, desiredFocus);
      const x = Math.abs(offset.dot(right));
      const y = offset.dot(vertical);
      const required = Math.max((x + 2.4) / (.77 * camera.aspect), (Math.abs(y) + 2.4) / (y < 0 ? .66 : .73));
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
    setTrackPoints(tracks[0], obsPts);
    setTrackPoints(tracks[1], subPts);
    currentContact = eng.contactTime ?? eng.duration;
    currentObsPts = eng.frames.length;
    currentDuration = eng.duration;
    if (eng.fovDeg) fov.setFovAngle(eng.fovDeg);
    if (eng.maxVisionRange) currentMaxRange = eng.maxVisionRange;
    cue.visible = false;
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
    observer.unit.quaternion.setFromUnitVectors(forward, direction.copy(sample.observerVelocity).normalize());
    subject.unit.position.copy(sample.subject);
    subject.unit.rotation.y = Math.atan2(-sample.subjectVelocity.x, -sample.subjectVelocity.z);
    if (sample.evading) {
      // Snappy ~500 deg/s FPV roll/pitch maneuver visual cue.
      subject.unit.rotation.z = Math.sin(sample.time * (sample.subjectSnapRate || 8.7)) * 0.85;
      subject.unit.rotation.x = Math.cos(sample.time * 6.5) * 0.35;
    } else {
      subject.unit.rotation.z = Math.sin(sample.time * 0.9) * 0.12;
      subject.unit.rotation.x = 0;
    }
    subject.rotors.forEach((rotor, i) => { rotor.rotation.y = (i % 2 ? -1 : 1) * (sample.time * 29 + i); });
    const frac = Math.min(1, Math.max(0, sample.time / Math.max(currentDuration, 0.01)));
    const segCount = currentObsPts > 1 ? Math.max(1, Math.floor(frac * (currentObsPts - 1))) : Math.floor(sample.time * sampleRate);
    for (const { active, full } of tracks) {
      active.visible = options.paths;
      full.visible = options.paths;
      active.geometry.instanceCount = segCount;
    }
    const pair = [sample.observer, sample.subject];
    verticals.forEach((line, i) => endpoints(line, pair[i], projected.set(pair[i].x, 0, pair[i].z)));
    const { nose, inside } = vision;
    fov.group.visible = options.cone && mode !== 'sensor';
    fov.group.position.copy(nose);
    fov.group.quaternion.copy(observer.unit.quaternion);
    // Realistic OV5647 detection range (default 35m, adjustable 15m-60m via slider).
    fov.group.scale.setScalar(currentMaxRange);
    const outOfAngle = sample.inAngle === false;
    fov.tint.set(outOfAngle ? alertRed : seekerGreen);
    laser.material.color.set(outOfAngle ? alertRed : (inside ? seekerGreen : '#9be8b0'));
    endpoints(laser, nose, sample.subject);
    laser.visible = options.vector && !sample.confirmed;
    if (vision.detection && options.vector && !sample.confirmed) {
      endpoints(errorLine, sample.subject, vision.detection);
      errorLine.visible = true;
    } else {
      errorLine.visible = false;
    }
    cue.visible = false;
    const pulseAge = sample.time - currentContact;
    pulse.position.copy(sample.subject);
    pulse.visible = sample.confirmed && pulseAge >= 0 && pulseAge <= 1.4;
    if (pulse.visible) {
      pulse.scale.setScalar(1.2 + 12 * pulseAge);
      pulse.material.opacity = 0.65 * (1 - pulseAge / 1.4);
    }

    if (!manual && (mode !== 'orbit' || reset)) {
      desiredFocus.copy(sample.observer).lerp(sample.subject, 0.5);
      if (mode === 'sensor') {
        desired.copy(nose);
        desired.y += 0.2;
        desiredFocus.copy(sample.subject);
      } else if (mode === 'orbit') {
        desired.copy(desiredFocus).add(new T.Vector3(54, 125, 84));
      } else {
        // Keep a consistent shoulder across the scripted pass, even as range goes to zero.
        const heading = headingAxis.copy(direction).setY(0).normalize();
        side.crossVectors(up, heading);
        chaseOffset.copy(heading).multiplyScalar(-.81).addScaledVector(side, .55);
        chaseOffset.y = .55;
        chaseOffset.normalize();
        const pass = T.MathUtils.smoothstep(sample.time, currentContact, currentContact + 1.5);
        desiredFocus.copy(sample.observer).lerp(sample.subject, .43 + .16*pass);
        const halfFov = Math.tan(T.MathUtils.degToRad(camera.fov / 2));
        const fit = Math.min(1.65, camera.aspect) * halfFov;
        const distance = Math.max(21, (sample.range * (.75 + .4*pass) + 4.3) / fit);
        desired.copy(desiredFocus).addScaledVector(chaseOffset, distance);
        const departure = T.MathUtils.smoothstep(sample.time, 0, 1.5);
        if (departure < 1) {
          // Begin at the central launch rings. Ease back to reveal the rest of the approaching path.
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
    const scale = h * camera.projectionMatrix.elements[5] / (2 * Math.max(depth, .01));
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
