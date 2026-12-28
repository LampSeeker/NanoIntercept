import * as T from 'three';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';

export function createSketch(scene) {
  const group = new T.Group();
  group.visible = false;
  scene.add(group);
  const markerGeometry = new T.OctahedronGeometry(1.1);
  const markerMaterial = new T.MeshBasicMaterial({ color: '#9dedff' });
  const points = new T.Group();
  group.add(points);
  const route = new Line2(new LineGeometry(), new LineMaterial({
    color: '#00f0ff', linewidth: 2.4, depthWrite: false,
  }));
  route.visible = false;
  group.add(route);
  const cursor = new T.Mesh(new T.OctahedronGeometry(0.8), new T.MeshBasicMaterial({
    color: '#adcaff', wireframe: true,
  }));
  cursor.visible = false;
  group.add(cursor);
  const probe = new T.Mesh(new T.SphereGeometry(1.4, 16, 10), new T.MeshBasicMaterial({
    color: new T.Color('#80ffd7').multiplyScalar(1.4),
  }));
  probe.visible = false;
  group.add(probe);
  const stems = new T.LineSegments(new T.BufferGeometry(), new T.LineDashedMaterial({
    color: '#7895b0', transparent: true, opacity: 0.65, dashSize: 0.9, gapSize: 0.85,
  }));
  group.add(stems);

  function setPoints(waypoints) {
    points.clear();
    const verticals = [];
    for (const [x, y, z] of waypoints) {
      const marker = new T.Mesh(markerGeometry, markerMaterial);
      marker.position.set(x, y, z);
      points.add(marker);
      verticals.push(x, 0, z, x, y, z);
    }
    stems.geometry.dispose();
    stems.geometry = new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(verticals, 3));
    stems.computeLineDistances();
    route.visible = waypoints.length >= 2;
    if (route.visible) {
      route.geometry.dispose();
      route.geometry = new LineGeometry().setPositions(waypoints.flat());
    }
  }
  function positionMarker(marker, position) {
    marker.visible = Boolean(position);
    if (position) marker.position.fromArray(position);
  }
  return {
    group, setPoints,
    setCursor(position) { positionMarker(cursor, position); },
    setProbe(position) { positionMarker(probe, position); },
  };
}

export function measureRoute(points) {
  const segments = [];
  let length = 0;
  for (let i = 1; i < points.length; i++) {
    const start = points[i - 1];
    const end = points[i];
    const size = Math.hypot(...end.map((axis, j) => axis - start[j]));
    if (size > 0) {
      segments.push({ start, end, size, offset: length });
      length += size;
    }
  }
  return { segments, length };
}

export function pointAlongRoute(route, distance) {
  const segment = route.segments.find(({ offset, size }) => offset + size >= distance) ?? route.segments.at(-1);
  if (!segment) return null;
  const fraction = Math.max(0, Math.min(1, (distance - segment.offset) / segment.size));
  return segment.start.map((axis, i) => axis + (segment.end[i] - axis) * fraction);
}
