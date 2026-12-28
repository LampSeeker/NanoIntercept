import * as T from 'three';
import { HDRLoader } from 'three/addons/loaders/HDRLoader.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { N8AOPostPass } from 'n8ao';
import { BloomEffect, EffectComposer, EffectPass, RenderPass, SMAAEffect, ToneMappingEffect, ToneMappingMode, VignetteEffect } from 'postprocessing';
import skyUrl from './assets/sky/table_mountain_2_puresky_4k.hdr?url';
import { forestAt, heightAt, LAKE, noise, RUNWAY, RUNWAY_HEIGHT, smooth } from './ground.js';
import { HZ } from './flights.js';

// Measured from the HDRI: where its sun stands, and the light its sun disc gives off above SKY_LIMIT.
// The sky is turned so that the sun sits left of the runway's far end.
const HDRI_SUN = new T.Vector3(.6403, .1266, .7577), SKY_LIMIT = 20;
const SUN = new T.Vector3(.8575, .1266, -.4985).normalize();
const SUNLIGHT = new T.Color().setRGB(3.91, 3.31, 1.65);
const HAZE = new T.Color().setRGB(.4, .5, .48), SUN_HAZE = new T.Color().setRGB(2.4, 2, .95);

// Haze takes the colour of the HDRI's horizon in each direction, so far hills melt into the sky.
const glsl = (v) => `vec3(${v.toArray().map((n) => n.toFixed(4))})`;
T.ShaderChunk.fog_pars_vertex += '\n#ifdef USE_FOG\nvarying vec3 vFogRay;\n#endif\n';
T.ShaderChunk.fog_vertex += '\n#ifdef USE_FOG\nvFogRay = (vec4(mvPosition.xyz, 0.) * viewMatrix).xyz;\n#endif\n';
T.ShaderChunk.fog_pars_fragment += '\n#ifdef USE_FOG\nvarying vec3 vFogRay;\n#endif\n';
T.ShaderChunk.fog_fragment = T.ShaderChunk.fog_fragment.replace('fogColor, fogFactor',
  `fogColor + ${glsl(SUN_HAZE)} * pow(max(dot(normalize(vFogRay), ${glsl(SUN)}), 0.), 10.), fogFactor`);
// Fade shadows out at the rim of the shadow map instead of cutting them off.
T.ShaderChunk.shadowmap_pars_fragment = T.ShaderChunk.shadowmap_pars_fragment.replace('return mix( 1.0, shadow, shadowIntensity );', `
  vec2 rim = abs(shadowCoord.xy * 2. - 1.);
  return mix(1., shadow, shadowIntensity * (1. - smoothstep(.8, 1., max(rim.x, rim.y))));`);

async function loadSky(scene, renderer) {
  const sky = await new HDRLoader().loadAsync(skyUrl), { data } = sky.image;
  // The directional light supplies the sun's energy, so cap the disc. Positive half floats sort like integers.
  const limit = T.DataUtils.toHalfFloat(SKY_LIMIT);
  for (let i = 0; i < data.length; i++) if (data[i] > limit) data[i] = limit;
  const pmrem = new T.PMREMGenerator(renderer);
  scene.environment = pmrem.fromEquirectangular(sky).texture;
  scene.background = new T.WebGLCubeRenderTarget(1536, { type: T.HalfFloatType }).fromEquirectangularTexture(renderer, sky).texture;
  const turn = Math.atan2(SUN.x, SUN.z) - Math.atan2(HDRI_SUN.x, HDRI_SUN.z);
  scene.backgroundRotation.y = scene.environmentRotation.y = turn;
  pmrem.dispose();
  sky.dispose();
}

function groundTexture(size, extent) {
  const pixels = new Uint8Array(size * size * 4);
  const field = new T.Color(), forest = new T.Color('#0f2118'), color = new T.Color();
  const hash = (a, b) => { const v = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return v - Math.floor(v); };
  for (let j = 0; j < size; j++) for (let i = 0; i < size; i++) {
    const x = (i / size - .5) * extent, z = (j / size - .5) * extent;
    const u = (x * .94 + z * .34 + 260 * noise(x, z, 2400, 31)) / 620, v = (z * .94 - x * .34) / 390;
    const tone = hash(Math.floor(u), Math.floor(v));
    field.setHSL(tone > .72 ? .13 : .66 - .1 * tone, .1 + .1 * tone, .2 + .17 * tone + .04 * noise(x, z, 300, 33));
    if (Math.min(u - Math.floor(u), (v - Math.floor(v)) * .63) < .06) field.multiplyScalar(.5);
    color.copy(field).lerp(forest, forestAt(x, z));
    if (heightAt(x, z) <= LAKE + .5) color.set('#123044');
    const at = 4 * (j * size + i);
    pixels.set([color.r, color.g, color.b].map((c) => 255 * T.MathUtils.clamp(c ** (1 / 2.2), 0, 1)), at);
    pixels[at + 3] = 255;
  }
  const map = new T.DataTexture(pixels, size, size);
  map.colorSpace = T.SRGBColorSpace;
  map.magFilter = T.LinearFilter;
  map.minFilter = T.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.anisotropy = 8;
  map.needsUpdate = true;
  return map;
}

// Tiling value noise with four independent channels.
function grainTexture(size = 256, cells = 64) {
  const random = T.MathUtils.seededRandom, data = new Uint8Array(size * size * 4);
  random(41);
  const lattice = Array.from({ length: cells * cells * 4 }, () => random());
  for (let j = 0; j < size; j++) for (let i = 0; i < size; i++) {
    const x = i * cells / size, y = j * cells / size, x0 = Math.floor(x), y0 = Math.floor(y);
    const u = smooth(0, 1, x - x0), v = smooth(0, 1, y - y0);
    for (let c = 0; c < 4; c++) {
      const at = (dx, dy) => lattice[4 * ((y0 + dy) % cells * cells + (x0 + dx) % cells) + c];
      data[4 * (j * size + i) + c] = 255 * T.MathUtils.lerp(T.MathUtils.lerp(at(0, 0), at(1, 0), u), T.MathUtils.lerp(at(0, 1), at(1, 1), u), v);
    }
  }
  const map = new T.DataTexture(data, size, size);
  map.wrapS = map.wrapT = T.RepeatWrapping;
  map.magFilter = T.LinearFilter;
  map.minFilter = T.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.needsUpdate = true;
  return map;
}

function addGround(scene) {
  const extent = 64000, geometry = new T.PlaneGeometry(extent, extent, 256, 256).rotateX(-Math.PI / 2);
  const p = geometry.attributes.position, uv = geometry.attributes.uv;
  for (let i = 0; i < p.count; i++) {
    // Squeeze vertices toward the centre, where the camera spends its time.
    const x = p.getX(i) * (.3 + .7 * (p.getX(i) / extent * 2) ** 2), z = p.getZ(i) * (.3 + .7 * (p.getZ(i) / extent * 2) ** 2);
    p.setXYZ(i, x, heightAt(x, z), z);
    uv.setXY(i, x / extent + .5, z / extent + .5);
  }
  geometry.computeVertexNormals();
  const material = new T.MeshStandardMaterial({ map: groundTexture(1024, extent), roughness: 1 });
  // One texel covers 62 m, so bend its edges and add fine grain. Mipmaps fade the grain out with distance.
  material.onBeforeCompile = (shader) => {
    shader.uniforms.grain = { value: grainTexture() };
    shader.fragmentShader = shader.fragmentShader.replace('#include <common>', '#include <common>\nuniform sampler2D grain;')
      .replace('#include <map_fragment>', `
      vec2 metres = vMapUv * ${extent.toFixed(1)};
      vec4 coarse = texture2D(grain, metres / 1900.) - .5;
      diffuseColor *= texture2D(map, (metres + 60. * coarse.rg) / ${extent.toFixed(1)});
      diffuseColor.rgb *= 1. + .5 * coarse.b + .8 * (texture2D(grain, metres / 230.).a - .5);`);
  };
  const ground = new T.Mesh(geometry, material);
  ground.receiveShadow = true;
  scene.add(ground);

  T.MathUtils.seededRandom(77);
  const random = T.MathUtils.seededRandom, dummy = new T.Object3D(), tint = new T.Color();
  // Trees live in square cells, so whole cells can be culled or drawn with a simpler shape.
  const cone = (r, h, y, sides) => new T.ConeGeometry(r, h, sides, 1, true).translate(0, y, 0);
  const detailed = mergeGeometries([cone(5.5, 13, 8, 6), cone(3.8, 10, 14, 6)]), simple = cone(5.5, 18, 10, 3);
  const bark = new T.MeshStandardMaterial({ roughness: 1 }), cells = new Map(), size = 1000;
  for (let tries = 0, count = 0; tries < 700000 && count < 110000; tries++) {
    const x = (random() - .5) * 15000, z = (random() - .5) * 13000;
    const y = heightAt(x, z);
    if (y <= LAKE + 1 || forestAt(x, z) < .35 + .5 * random()) continue;
    dummy.position.set(x, y - 1, z);
    dummy.scale.setScalar(.7 + .9 * random());
    dummy.updateMatrix();
    const key = `${Math.floor(x / size)},${Math.floor(z / size)}`;
    if (!cells.has(key)) cells.set(key, []);
    cells.get(key).push([dummy.matrix.clone(), tint.setHSL(.36 + .06 * random(), .22, .05 + .05 * random()).clone()]);
    count++;
  }
  const forest = [...cells.values()].map((list) => {
    const near = new T.InstancedMesh(detailed, bark, list.length), far = new T.InstancedMesh(simple, bark, list.length);
    list.forEach(([matrix, color], i) => { near.setMatrixAt(i, matrix); near.setColorAt(i, color); });
    far.instanceMatrix = near.instanceMatrix;
    far.instanceColor = near.instanceColor;
    near.castShadow = near.receiveShadow = far.castShadow = far.receiveShadow = true;
    near.computeBoundingSphere();
    far.boundingSphere = near.boundingSphere;
    scene.add(near, far);
    return { near, far, total: list.length, centre: near.boundingSphere.center, radius: near.boundingSphere.radius };
  });

  const asphalt = new T.Mesh(new T.PlaneGeometry(RUNWAY.length, RUNWAY.width).rotateX(-Math.PI / 2),
    new T.MeshStandardMaterial({ color: '#23272d', roughness: .9 }));
  asphalt.position.y = RUNWAY_HEIGHT;
  asphalt.receiveShadow = true;
  scene.add(asphalt);

  const lights = [], colors = [];
  const light = (x, z, up, color, gain = 1) => {
    lights.push(x, heightAt(x, z) + up, z);
    tint.set(color).multiplyScalar(gain);
    colors.push(tint.r, tint.g, tint.b);
  };
  for (let x = -RUNWAY.length / 2; x <= RUNWAY.length / 2; x += 60) for (const z of [-26, 26]) light(x, z, 3, '#ffe2ac', 1.6);
  for (let z = -22; z <= 22; z += 6) { light(-910, z, 3, '#48ff8d', 1.5); light(910, z, 3, '#ff4a3a', 1.5); }
  for (const [cx, cz, radius, n] of [[-5200, -6400, 900, 480], [6900, 3800, 1100, 620], [-8200, 6100, 800, 380], [9800, -7600, 1500, 800], [900, 10200, 1300, 640]]) {
    for (let i = 0; i < n; i++) {
      const a = random() * 6.283, r = radius * random() ** .8;
      light(cx + r * Math.cos(a) * 1.5, cz + r * Math.sin(a), 6, random() > .25 ? '#ff9f45' : '#b9d2ff', .12 + .5 * random() ** 3);
    }
  }
  scene.add(new T.Points(
    new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(lights, 3)).setAttribute('color', new T.Float32BufferAttribute(colors, 3)),
    new T.PointsMaterial({ size: 2, sizeAttenuation: false, vertexColors: true, transparent: true, depthWrite: false, blending: T.AdditiveBlending, fog: false }),
  ));

  // Trees sit in random order within a cell, so drawing fewer of them thins the forest evenly.
  return function updateForest(camera) {
    const zoom = 55 / camera.fov;
    for (const cell of forest) {
      const distance = Math.max(0, camera.position.distanceTo(cell.centre) - cell.radius) / zoom;
      cell.near.visible = distance < (cell.near.visible ? 750 : 650); // the gap stops flicker at the boundary
      cell.far.visible = !cell.near.visible && distance < 9000;
      cell.far.count = Math.ceil(cell.total * (1 - .65 * smooth(2500, 7000, distance)));
    }
  };
}

// The sun is so low that the map can cover a wide strip of ground with little height.
function createSun(scene) {
  const sun = new T.DirectionalLight(SUNLIGHT, 1), { camera, mapSize } = sun.shadow;
  sun.castShadow = true;
  mapSize.set(4096, 2048);
  camera.near = 1;
  camera.far = 4000;
  scene.add(sun, sun.target);
  const right = new T.Vector3(0, 1, 0).cross(SUN).normalize(), up = SUN.clone().cross(right);
  // Moves in whole texels, so shadow edges do not crawl.
  return function updateShadow(focus, radius) {
    const height = radius * .35, across = 2 * radius / mapSize.x, along = 2 * height / mapSize.y;
    if (camera.right !== radius) {
      camera.left = -radius; camera.right = radius;
      camera.bottom = -height; camera.top = height;
      camera.updateProjectionMatrix();
      sun.shadow.normalBias = 3 * along;
    }
    const x = focus.dot(right), y = focus.dot(up);
    sun.target.position.copy(focus)
      .addScaledVector(right, Math.round(x / across) * across - x).addScaledVector(up, Math.round(y / along) * along - y);
    sun.position.copy(sun.target.position).addScaledVector(SUN, 2000);
  };
}

export function createScene(canvas) {
  // The composer draws to its own buffers and applies ACES tone mapping and sRGB at the end.
  const renderer = new T.WebGLRenderer({ canvas, antialias: false, depth: false, powerPreference: 'high-performance' });
  renderer.toneMappingExposure = 1.25;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFShadowMap; // three r182 dropped PCFSoftShadowMap; this one is soft
  const scene = new T.Scene();
  scene.background = HAZE;
  scene.fog = new T.FogExp2(HAZE, .000062);
  const updateForest = addGround(scene), updateShadow = createSun(scene);
  const fill = new T.HemisphereLight('#86a9d8', '#1b2520', 1.1); // until the sky has loaded, or if it cannot
  scene.add(fill);
  loadSky(scene, renderer).then(() => scene.remove(fill), (error) => console.error('Sky failed to load', error));
  const camera = new T.PerspectiveCamera(55, 1, 2, 70000);

  const composer = new EffectComposer(renderer, { frameBufferType: T.HalfFloatType });
  const occlusion = new N8AOPostPass(scene, camera);
  Object.assign(occlusion.configuration, { halfRes: true, screenSpaceRadius: true, aoRadius: 48, distanceFalloff: 1, intensity: 3, gammaCorrection: false });
  composer.addPass(new RenderPass(scene, camera));
  composer.addPass(occlusion);
  composer.addPass(new EffectPass(camera,
    new BloomEffect({ mipmapBlur: true, intensity: .4, luminanceThreshold: 1.5, luminanceSmoothing: .5 }),
    new VignetteEffect({ offset: .3, darkness: .45 }),
    new ToneMappingEffect({ mode: ToneMappingMode.ACES_FILMIC })));
  composer.addPass(new EffectPass(camera, new SMAAEffect()));
  return { renderer, scene, camera, composer, occlusion, updateForest, updateShadow };
}

// Generic airframes, in metres. The nose points along -Z.
const MODELS = {
  jet: { length: 13, radius: .75, span: 9.6, root: 4.2, tip: 1.3, sweep: 3.4, wingZ: .6, tail: 4.6, fin: 2.5, canopy: true, nozzle: true },
  airliner: { length: 39, radius: 1.95, span: 35, root: 7.2, tip: 1.7, sweep: 8, wingZ: -1, tail: 13, fin: 6.4, pods: [5.6] },
  light: { length: 8.2, radius: .62, span: 11, root: 1.6, tip: 1.2, sweep: .15, wingZ: -1, wingY: .72, tail: 3.4, fin: 1.5, propeller: true },
  glider: { length: 6.8, radius: .36, span: 18, root: .95, tip: .4, sweep: .2, wingZ: -.7, wingY: .25, tail: 2.8, fin: 1.35, canopy: true },
};

function surface(root, tip, sweep, span, thickness) {
  const outline = new T.Shape([[0, 0], [span, sweep], [span, sweep + tip], [0, root]].map(([x, y]) => new T.Vector2(x, y)));
  return new T.ExtrudeGeometry(outline, { depth: thickness, bevelEnabled: false }).translate(0, 0, -thickness / 2).rotateX(Math.PI / 2);
}

// A 5-inch quad at its real size: 223 mm between opposite motors.
function createQuad(color) {
  const group = new T.Group(), arm = .223 / 2 / Math.SQRT2;
  const carbon = new T.MeshStandardMaterial({ color: '#1b1f24', roughness: .5 }), accent = new T.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: .35 });
  const blur = new T.MeshBasicMaterial({ color, transparent: true, opacity: .28, side: T.DoubleSide, depthWrite: false });
  const add = (geometry, material, x, y, z, turn = 0) => {
    const mesh = new T.Mesh(geometry, material);
    mesh.position.set(x, y, z);
    mesh.rotation.y = turn;
    mesh.castShadow = mesh.receiveShadow = !material.transparent;
    group.add(mesh);
  };
  for (const turn of [Math.PI / 4, -Math.PI / 4]) add(new T.BoxGeometry(.223, .005, .014), carbon, 0, 0, 0, turn);
  add(new T.BoxGeometry(.04, .028, .13), carbon, 0, .017, 0);
  add(new T.BoxGeometry(.036, .032, .076), accent, 0, .048, .008); // battery
  add(new T.BoxGeometry(.022, .022, .02), accent, 0, .02, -.072); // camera
  const motor = new T.CylinderGeometry(.0145, .0145, .02, 14), disc = new T.CircleGeometry(.0648, 28).rotateX(-Math.PI / 2);
  for (const x of [-arm, arm]) for (const z of [-arm, arm]) { add(motor, accent, x, .012, z); add(disc, blur, x, .027, z); }
  group.userData = { strobe: new T.Object3D(), size: 1.2 }; // size also sets the chase distance
  return group;
}

export function createAircraft(kind, color) {
  if (kind === 'drone') return createQuad(color);
  const m = MODELS[kind], group = new T.Group(), body = [], trim = [], r = m.radius;
  const flat = (g) => { const n = g.index ? g.toNonIndexed() : g; n.deleteAttribute('uv'); return n; };
  const profile = [[0, 0], [.35, .04], [.72, .11], [1, .24], [1, .58], [.72, .82], [m.nozzle ? .6 : .16, 1], [0, 1]];
  body.push(flat(new T.LatheGeometry(profile.map(([x, y]) => new T.Vector2(x * r, (y - .5) * m.length)), 20).rotateX(Math.PI / 2)));
  const pair = (list, g) => {
    list.push(flat(g));
    const other = flat(g.clone()).scale(-1, 1, 1), p = other.attributes.position;
    for (let i = 0; i < p.count; i += 3) { // mirroring flips the winding
      const a = new T.Vector3().fromBufferAttribute(p, i + 1), b = new T.Vector3().fromBufferAttribute(p, i + 2);
      p.setXYZ(i + 1, ...b); p.setXYZ(i + 2, ...a);
    }
    other.computeVertexNormals();
    list.push(other);
  };
  const rear = m.length * .5, half = m.span / 2, thick = Math.max(.09, m.root * .035);
  pair(body, surface(m.root, m.tip, m.sweep, half, thick).translate(0, m.wingY ?? -r * .3, m.wingZ - m.root / 2));
  pair(trim, surface(m.tip, m.tip * .8, m.sweep * .06, half * .07, thick * 1.4).translate(half, m.wingY ?? -r * .3, m.wingZ - m.root / 2 + m.sweep));
  const chord = m.fin * .75;
  pair(body, surface(chord, chord * .5, chord * .5, m.tail / 2, thick * .8).translate(0, r * .2, rear - chord * 1.25));
  trim.push(flat(surface(chord * 1.4, chord * .6, chord * .9, m.fin, thick).rotateZ(Math.PI / 2).translate(0, r * .2, rear - chord * 1.65)));
  for (const x of m.pods ?? []) pair(trim, new T.CylinderGeometry(.95, .7, 4, 16).rotateX(-Math.PI / 2).translate(x, -r - .5, -2.6));

  const paint = new T.MeshStandardMaterial({ color: '#dfe5ea', roughness: .38, metalness: .15 });
  const accent = new T.MeshStandardMaterial({ color, roughness: .42, emissive: color, emissiveIntensity: .18 });
  const dark = new T.MeshStandardMaterial({ color: '#0b141d', roughness: .12, metalness: .5 });
  group.add(new T.Mesh(mergeGeometries(body), paint), new T.Mesh(mergeGeometries(trim), accent));
  if (m.canopy) {
    const canopy = new T.Mesh(new T.SphereGeometry(1, 20, 12).scale(r * .66, r * .8, m.length * .125), dark);
    canopy.position.set(0, r * .55, -m.length * .22);
    group.add(canopy);
  }
  if (kind === 'light') {
    const cabin = new T.Mesh(new T.BoxGeometry(r * 1.7, r * .9, 1.9), dark);
    cabin.position.set(0, r * .75, -.9);
    group.add(cabin);
  }
  for (const mesh of group.children) mesh.castShadow = mesh.receiveShadow = true;
  if (m.propeller) {
    const disc = new T.Mesh(new T.CircleGeometry(.95, 32), new T.MeshBasicMaterial({ color: '#c3ccd4', transparent: true, opacity: .2, side: T.DoubleSide, depthWrite: false }));
    disc.position.z = -m.length / 2;
    group.add(disc);
  }
  const wingZ = m.wingZ - m.root / 2 + m.sweep, wingY = m.wingY ?? -r * .3;
  const lamp = (x, y, z, hex) => {
    const sprite = new T.Points(new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute([x, y, z], 3)),
      new T.PointsMaterial({ color: hex, size: 3.5, sizeAttenuation: false, transparent: true, depthWrite: false, blending: T.AdditiveBlending, fog: false }));
    group.add(sprite);
    return sprite;
  };
  lamp(-half, wingY, wingZ, '#ff3524');
  lamp(half, wingY, wingZ, '#33ff7a');
  group.userData = { strobe: lamp(0, m.fin + r * .2, rear, '#ffffff'), size: Math.max(m.length, m.span) };
  return group;
}

export const trailUniforms = { now: { value: 0 }, pixel: { value: 1 }, seconds: { value: 45 } };

const TRAIL_STRIDE = 2;

// Writes the ribbon vertices for one recorded sample and draws the ribbon up to it.
export function extendTrail(mesh, track, i) {
  if (i % TRAIL_STRIDE) return;
  const { position, tangent3 } = mesh.geometry.attributes, n = i / TRAIL_STRIDE;
  const p = track.position, a = 3 * Math.max(0, i - 1), b = 3 * Math.min(track.last, i + 1);
  for (const v of [2 * n, 2 * n + 1]) {
    position.setXYZ(v, p[3 * i], p[3 * i + 1], p[3 * i + 2]);
    tangent3.setXYZ(v, p[b] - p[a], p[b + 1] - p[a + 1], p[b + 2] - p[a + 2]);
  }
  position.needsUpdate = tangent3.needsUpdate = true;
  mesh.geometry.setDrawRange(0, 6 * n);
}

// A camera-facing ribbon that holds the whole path. Seeking only changes the `now` uniform.
export function createTrail(track, color) {
  const count = Math.ceil(track.speed.length / TRAIL_STRIDE), side = [], time = [], index = [];
  for (let n = 0; n < count; n++) {
    side.push(-1, 1);
    time.push(n * TRAIL_STRIDE / HZ, n * TRAIL_STRIDE / HZ);
    if (n < count - 1) index.push(2*n, 2*n + 1, 2*n + 2, 2*n + 2, 2*n + 1, 2*n + 3);
  }
  const geometry = new T.BufferGeometry().setIndex(index);
  geometry.setAttribute('position', new T.BufferAttribute(new Float32Array(count * 6), 3));
  geometry.setAttribute('tangent3', new T.BufferAttribute(new Float32Array(count * 6), 3));
  geometry.setAttribute('side', new T.Float32BufferAttribute(side, 1));
  geometry.setAttribute('time', new T.Float32BufferAttribute(time, 1));
  const mesh = new T.Mesh(geometry, new T.ShaderMaterial({
    transparent: true, depthWrite: false, side: T.DoubleSide,
    uniforms: { ...trailUniforms, color: { value: new T.Color(color) }, width: { value: 5 } },
    vertexShader: `
      attribute vec3 tangent3;
      attribute float side, time;
      uniform float pixel, width;
      varying float vTime, vSide, vDepth;
      void main() {
        vTime = time; vSide = side;
        vec4 p = modelViewMatrix * vec4(position, 1.);
        vDepth = -p.z;
        vec3 across = cross((modelViewMatrix * vec4(tangent3 + 1e-4, 0.)).xyz, p.xyz);
        // Constant width in pixels with a minimum size in metres up close.
        p.xyz += normalize(across + vec3(1e-5)) * side * max(.35, .5 * width * pixel * max(0., -p.z));
        gl_Position = projectionMatrix * p;
      }`,
    fragmentShader: `
      uniform vec3 color;
      uniform float now, seconds;
      varying float vTime, vSide, vDepth;
      void main() {
        float age = now - vTime;
        if (age < 0. || age > seconds) discard;
        float fade = 1. - age / seconds;
        gl_FragColor = vec4(color, .9 * sqrt(fade) * smoothstep(5., 25., vDepth) * (1. - smoothstep(.55, 1., abs(vSide))));
        #include <colorspace_fragment>
      }`,
  }));
  mesh.frustumCulled = false;
  for (let i = 0; i <= track.last; i += TRAIL_STRIDE) extendTrail(mesh, track, i);
  return mesh;
}
