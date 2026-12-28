import { measureRoute, pointAlongRoute } from './sketch.js';

export function bindPathEditor(scene, onModeChange) {
  const elements = Object.fromEntries([
    'draw-mode', 'altitude', 'altitude-readout', 'pace', 'pace-readout', 'path-length', 'point-count',
    'preview-route', 'undo-point', 'clear-path', 'waypoint-list', 'coordinate-form', 'coordinate-x', 'coordinate-z',
  ].map((id) => [id, document.getElementById(id)]));
  if (!scene) {
    elements['draw-mode'].disabled = true;
    return null;
  }
  const waypoints = [];
  const maxPoints = 64;
  let route = measureRoute(waypoints);
  let distance = 0;
  let playing = false;
  let enabled = false;
  let pointerStart;

  function setPlaying(value) {
    playing = value;
    elements['preview-route'].textContent = playing ? 'PAUSE PATH' : 'PLAY PATH';
  }

  function updateRoute() {
    route = measureRoute(waypoints);
    distance = 0;
    setPlaying(false);
    scene.sketch.setPoints(waypoints);
    scene.sketch.setProbe(null);
    elements['path-length'].textContent = `${route.length.toFixed(1)} m`;
    elements['point-count'].textContent = waypoints.length;
    elements['preview-route'].disabled = route.length === 0;
    elements['undo-point'].disabled = elements['clear-path'].disabled = waypoints.length === 0;
    elements['coordinate-form'].querySelector('button').disabled = waypoints.length >= maxPoints;
    elements['waypoint-list'].replaceChildren(...waypoints.map((point, index) => {
      const item = document.createElement('li');
      for (const value of [String(index + 1).padStart(2, '0'), ...point]) {
        const cell = document.createElement('span');
        cell.textContent = value;
        item.append(cell);
      }
      return item;
    }));
    elements['waypoint-list'].scrollTop = elements['waypoint-list'].scrollHeight;
  }

  function add(point) {
    if (!point || waypoints.length >= maxPoints) return;
    if (waypoints.at(-1)?.every((value, index) => value === point[index])) return;
    waypoints.push(point);
    updateRoute();
  }

  elements['draw-mode'].addEventListener('click', () => {
    enabled = !enabled;
    pointerStart = undefined;
    setPlaying(false);
    elements['draw-mode'].textContent = enabled ? 'BACK TO EXERCISE' : 'DRAW PATH';
    elements['draw-mode'].setAttribute('aria-pressed', String(enabled));
    scene.sketch.setCursor(null);
    onModeChange(enabled);
  });
  elements.altitude.addEventListener('input', () => {
    elements['altitude-readout'].textContent = `${elements.altitude.value} m`;
    scene.sketch.setCursor(null);
  });
  elements.pace.addEventListener('input', () => {
    elements['pace-readout'].textContent = `${elements.pace.value} m/s`;
  });
  elements['preview-route'].addEventListener('click', () => {
    if (!route.length) return;
    if (!playing && distance >= route.length) distance = 0;
    setPlaying(!playing);
  });
  elements['undo-point'].addEventListener('click', () => {
    waypoints.pop();
    updateRoute();
  });
  elements['clear-path'].addEventListener('click', () => {
    waypoints.length = 0;
    updateRoute();
  });
  elements['coordinate-form'].addEventListener('submit', (event) => {
    event.preventDefault();
    add([elements['coordinate-x'].valueAsNumber, elements.altitude.valueAsNumber, elements['coordinate-z'].valueAsNumber]);
  });
  scene.canvas.addEventListener('pointerdown', (event) => {
    if (enabled && event.isPrimary && event.button === 0) pointerStart = [event.clientX, event.clientY];
  });
  scene.canvas.addEventListener('pointermove', (event) => {
    if (enabled && event.pointerType !== 'touch') {
      scene.sketch.setCursor(scene.pickPoint(event.clientX, event.clientY, elements.altitude.valueAsNumber));
    }
  });
  scene.canvas.addEventListener('pointerup', (event) => {
    if (enabled && event.isPrimary && pointerStart) {
      const [x, y] = pointerStart;
      if (Math.hypot(x - event.clientX, y - event.clientY) < 5) {
        add(scene.pickPoint(event.clientX, event.clientY, elements.altitude.valueAsNumber));
      }
    }
    pointerStart = undefined;
  });
  scene.canvas.addEventListener('pointercancel', () => { pointerStart = undefined; });
  scene.canvas.addEventListener('pointerleave', () => { scene.sketch.setCursor(null); });

  return {
    tick(delta) {
      if (!playing) return;
      distance = Math.min(route.length, distance + delta * elements.pace.valueAsNumber);
      scene.sketch.setProbe(pointAlongRoute(route, distance));
      if (distance >= route.length) setPlaying(false);
    },
  };
}
