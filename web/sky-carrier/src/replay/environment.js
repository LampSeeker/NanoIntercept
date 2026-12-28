import * as T from 'three';
import { halfAngle } from './vision.js';

export function createSkyDome() {
  // War Thunder Sensor View / Tacview atmospheric sky dome:
  // deep cobalt-navy zenith -> rich royal blue -> bright cyan-haze horizon.
  const skyGeo = new T.SphereGeometry(560, 48, 32);
  const skyMat = new T.ShaderMaterial({
    side: T.BackSide,
    depthWrite: false,
    fog: false,
    uniforms: {
      zenithColor: { value: new T.Color('#051133') },
      midSkyColor: { value: new T.Color('#0e2a63') },
      lowerSkyColor: { value: new T.Color('#1f568a') },
      horizonColor: { value: new T.Color('#6db4be') },
      groundColor: { value: new T.Color('#111715') },
    },
    vertexShader: `
      varying vec3 vWorldDir;
      void main() {
        vec4 wp = modelMatrix * vec4(position, 1.0);
        vWorldDir = normalize(position);
        gl_Position = projectionMatrix * viewMatrix * wp;
      }`,
    fragmentShader: `
      varying vec3 vWorldDir;
      uniform vec3 zenithColor, midSkyColor, lowerSkyColor, horizonColor, groundColor;
      void main() {
        float h = vWorldDir.y;
        vec3 col;
        if (h >= 0.0) {
          float t1 = smoothstep(0.0, 0.16, h);
          float t2 = smoothstep(0.12, 0.45, h);
          float t3 = smoothstep(0.40, 0.92, h);
          col = mix(horizonColor, lowerSkyColor, t1);
          col = mix(col, midSkyColor, t2);
          col = mix(col, zenithColor, t3);
        } else {
          float tg = smoothstep(0.0, -0.18, h);
          col = mix(horizonColor * 0.72, groundColor, tg);
        }
        // Subtle luminous horizon haze glow band (crisp, not washed out).
        float band = exp(-pow(abs(h - 0.01) * 20.0, 2.0));
        col = mix(col, vec3(0.46, 0.78, 0.80), band * 0.22);
        gl_FragColor = vec4(col, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
  });
  const dome = new T.Mesh(skyGeo, skyMat);
  dome.frustumCulled = false;
  return dome;
}

export function addLandscape(scene) {
  // Wide muted topographic/satellite terrain plane at Y = 0 with faint tactical grid lines.
  const size = 900;
  const terrain = new T.PlaneGeometry(size, size, 128, 128).rotateX(-Math.PI / 2);
  const coords = terrain.attributes.position;
  for (let i = 0; i < coords.count; i++) {
    const x = coords.getX(i), z = coords.getZ(i);
    // Keep engagement center flat near Y = 0, gentle topographic relief farther out.
    const dist = Math.hypot(x, z);
    const reliefMask = T.MathUtils.smoothstep(dist, 55, 220);
    const h = (2.6 * Math.sin(0.028 * x + 1.4 * Math.cos(z * 0.021)) * Math.cos(0.025 * z)
      + 1.1 * Math.cos(0.06 * z + 0.05 * x)) * reliefMask;
    coords.setY(i, h - 0.05);
  }
  terrain.computeVertexNormals();

  const horizonHex = new T.Color('#5a9aa6');
  const field = new T.Mesh(terrain, new T.ShaderMaterial({
    uniforms: {
      horizonColor: { value: horizonHex },
    },
    vertexShader: `
      varying vec3 vPos;
      void main() {
        vPos = position;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: `
      varying vec3 vPos;
      uniform vec3 horizonColor;

      float hash(vec2 p) {
        return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
      }

      float noise(vec2 p) {
        vec2 i = floor(p);
        vec2 f = fract(p);
        vec2 u = f * f * (3.0 - 2.0 * f);
        return mix(
          mix(hash(i + vec2(0.0, 0.0)), hash(i + vec2(1.0, 0.0)), u.x),
          mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), u.x),
          u.y
        );
      }

      float fbm(vec2 p) {
        float v = 0.0;
        float a = 0.5;
        for (int i = 0; i < 4; i++) {
          v += a * noise(p);
          p *= 2.03;
          a *= 0.5;
        }
        return v;
      }

      float gridLine(float coord) {
        float d = max(fwidth(coord), 0.0001);
        return (1.0 - smoothstep(0.0, d * 1.15, abs(fract(coord + 0.5) - 0.5))) * (1.0 - smoothstep(0.35, 0.9, d));
      }

      void main() {
        vec2 uv = vPos.xz * 0.022;
        float n1 = fbm(uv);
        float n2 = fbm(uv * 2.8 + vec2(4.2, -1.9));
        float fieldPatch = smoothstep(0.42, 0.72, n1);
        float ridgeDetail = smoothstep(0.48, 0.78, n2);

        // High-contrast dark tactical olive/charcoal terrain (#161E1B) matching reference screenshot.
        vec3 darkForest = vec3(0.055, 0.082, 0.070);
        vec3 mutedSlate = vec3(0.086, 0.118, 0.106);
        vec3 paleMeadow = vec3(0.145, 0.185, 0.168);
        vec3 baseColor = mix(darkForest, mutedSlate, fieldPatch);
        baseColor = mix(baseColor, paleMeadow, ridgeDetail * 0.45);

        // Crisp topographic elevation contour lines.
        float contour = gridLine(vPos.y * 0.55);
        baseColor += vec3(0.05, 0.09, 0.07) * contour;

        // Sharp tactical coordinate grid lines (minor 10m, major 50m).
        float minorGrid = max(gridLine(vPos.x * 0.1), gridLine(vPos.z * 0.1));
        float majorGrid = max(gridLine(vPos.x * 0.02), gridLine(vPos.z * 0.02));
        vec3 gridColor = vec3(0.22, 0.58, 0.50);
        baseColor = mix(baseColor, gridColor, minorGrid * 0.18 + majorGrid * 0.36);

        // Very light horizon haze (90% reduction from previous washed-out fog).
        float dist = length(cameraPosition - vPos);
        float fogFactor = 1.0 - exp(-pow(dist * 0.0012, 1.8));
        vec3 finalColor = mix(baseColor, horizonColor, clamp(fogFactor, 0.0, 0.48));

        gl_FragColor = vec4(finalColor, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
  }));
  scene.add(field);

  // Empty hidden group kept for API compatibility with scene.js toggle.
  const particles = new T.Group();
  particles.visible = false;
  scene.add(particles);

  return { field, particles };
}

export function createFov(initialFovDeg = halfAngle * 2) {
  const group = new T.Group();
  // Default emerald/lime green matching the War Thunder Sensor View reference.
  const tint = new T.Color('#32ff64');

  let currentFovDeg = -1;

  // Outer wide-angle periphery (OV5647 up to 160° D-FOV): faint translucent fill (opacity ~0.06).
  const outerMat = new T.MeshBasicMaterial({
    transparent: true,
    opacity: 0.06,
    side: T.DoubleSide,
    depthWrite: false,
    blending: T.NormalBlending,
  });
  outerMat.color = tint;

  // Inner high-confidence core (60°): brighter translucent green (opacity ~0.16).
  const coreMat = new T.MeshBasicMaterial({
    transparent: true,
    opacity: 0.16,
    side: T.DoubleSide,
    depthWrite: false,
    blending: T.NormalBlending,
  });
  coreMat.color = tint;

  const ringMat = new T.LineBasicMaterial({ transparent: true, opacity: 0.72, depthWrite: false });
  ringMat.color = tint;
  const coreRingMat = new T.LineBasicMaterial({ transparent: true, opacity: 0.82, depthWrite: false });
  coreRingMat.color = tint;
  const rayMat = new T.LineBasicMaterial({ transparent: true, opacity: 0.36, depthWrite: false });
  rayMat.color = tint;

  const outerMesh = new T.Mesh(new T.BufferGeometry(), outerMat);
  const coreMesh = new T.Mesh(new T.BufferGeometry(), coreMat);
  const ringLine = new T.Line(new T.BufferGeometry(), ringMat);
  const coreRingLine = new T.Line(new T.BufferGeometry(), coreRingMat);
  const rayGroup = new T.Group();
  group.add(outerMesh, coreMesh, ringLine, coreRingLine, rayGroup);

  function setFovAngle(fovDeg) {
    // Clamp strictly <= 160 deg (tan(90 deg) = Infinity).
    const clamped = T.MathUtils.clamp(fovDeg, 30, 160);
    if (Math.abs(clamped - currentFovDeg) < 0.05) return;
    currentFovDeg = clamped;

    const height = 1.0;
    const outerHalfRad = T.MathUtils.degToRad(clamped * 0.5);
    const outerRadius = height * Math.tan(outerHalfRad);

    // Inner high-confidence core is 60° (or clamped to outer FOV if narrower).
    const coreHalfRad = T.MathUtils.degToRad(Math.min(60, clamped) * 0.5);
    const coreRadius = height * Math.tan(coreHalfRad);

    outerMesh.geometry.dispose();
    outerMesh.geometry = new T.ConeGeometry(outerRadius, height, 96, 1, true)
      .translate(0, -height / 2, 0).rotateX(Math.PI / 2);

    coreMesh.geometry.dispose();
    coreMesh.geometry = new T.ConeGeometry(coreRadius, height, 64, 1, true)
      .translate(0, -height / 2, 0).rotateX(Math.PI / 2);

    const rimPoint = (r, z, azimuth) => new T.Vector3(
      r * Math.cos(azimuth),
      r * Math.sin(azimuth),
      -z,
    );
    const outerRing = Array.from({ length: 129 }, (_, i) => rimPoint(outerRadius, height, Math.PI * i / 64));
    const coreRing = Array.from({ length: 97 }, (_, i) => rimPoint(coreRadius, height, Math.PI * i / 48));

    ringLine.geometry.dispose();
    ringLine.geometry = new T.BufferGeometry().setFromPoints(outerRing);
    coreRingLine.geometry.dispose();
    coreRingLine.geometry = new T.BufferGeometry().setFromPoints(coreRing);

    while (rayGroup.children.length > 0) {
      const child = rayGroup.children.pop();
      child.geometry.dispose();
    }
    for (let i = 0; i < 8; i++) {
      const azimuth = i * Math.PI / 4;
      rayGroup.add(new T.Line(
        new T.BufferGeometry().setFromPoints([new T.Vector3(), rimPoint(outerRadius, height, azimuth)]),
        rayMat,
      ));
    }
  }

  setFovAngle(initialFovDeg);
  return { group, tint, setFovAngle };
}
