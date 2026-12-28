import { contactTime } from './exercise.js';

const yellow = '#ffe030';
const cyan = '#00d8ff';
const green = '#32ff64';
const red = '#ff2a2a';
const tau = Math.PI * 2;
const byId = (id) => document.getElementById(id);

function text(id, value) {
  const el = byId(id);
  if (el && el.textContent !== value) el.textContent = value;
}

function compass(ctx, w, heading) {
  const small = w <= 640;
  const center = Math.round(w / 2), y = small ? 90 : 36;
  const width = Math.min(420, w * (small ? 0.85 : w <= 1100 ? 0.42 : 0.32), w - (w > 1100 ? 700 : 0));
  ctx.save();
  ctx.translate(center, y);
  ctx.font = '11px Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.lineWidth = 1;
  for (let angle = Math.floor(heading - 45); angle <= heading + 45; angle++) {
    const x = Math.round((angle - heading) * 5);
    if (Math.abs(x) > width / 2 || Math.abs(x) < 27) continue;
    const degrees = (angle + 360) % 360;
    ctx.globalAlpha = Math.min(1, (width / 2 - Math.abs(x)) / 40);
    ctx.fillStyle = degrees % 5 ? 'rgba(210, 232, 248, 0.55)' : '#f0f8ff';
    ctx.fillRect(x, 4, 1, degrees % 5 ? 4 : 9);
    if (degrees % 10 === 0 && Math.abs(x) > 38) {
      ctx.fillText(['N', 'E', 'S', 'W'][degrees / 90] ?? String(degrees).padStart(3, '0'), x, -3);
    }
  }
  ctx.globalAlpha = 1;
  ctx.fillStyle = 'rgba(10, 14, 20, 0.72)';
  ctx.fillRect(-24, -15, 48, 26);
  ctx.strokeStyle = cyan;
  ctx.strokeRect(-24.5, -14.5, 49, 25);
  ctx.fillStyle = '#effaff';
  ctx.font = 'bold 13px Consolas, monospace';
  ctx.fillText(String(Math.round(heading) % 360).padStart(3, '0') + '°', 0, 3);
  ctx.fillStyle = cyan;
  ctx.beginPath();
  ctx.moveTo(-4, 15); ctx.lineTo(4, 15); ctx.lineTo(0, 20); ctx.fill();
  ctx.restore();
}

function altitude(ctx, w, h, value) {
  if (w < 830 || h < 540) return;
  ctx.save();
  ctx.translate(w - 32, Math.round(h * 0.48));
  ctx.font = '11px Consolas, monospace';
  ctx.textAlign = 'right';
  for (let m = Math.floor(value) - 15; m <= value + 15; m++) {
    const y = Math.round((value - m) * 8);
    if (Math.abs(y) < 17) continue;
    ctx.globalAlpha = Math.min(1, (126 - Math.abs(y)) / 35);
    ctx.fillStyle = m % 5 ? 'rgba(210, 232, 248, 0.45)' : '#eaf6ff';
    ctx.fillRect(0, y, m % 5 ? -7 : -15, 1);
    if (m % 5 === 0) ctx.fillText(m, -22, y + 4);
  }
  ctx.globalAlpha = 1;
  ctx.fillStyle = '#dbeeff';
  ctx.fillText('ALT / M', 0, -135);
  ctx.fillStyle = 'rgba(10, 14, 20, 0.78)';
  ctx.fillRect(-55, -13, 55, 26);
  ctx.strokeStyle = yellow;
  ctx.strokeRect(-54.5, -12.5, 54, 25);
  ctx.fillStyle = yellow;
  ctx.font = 'bold 13px Consolas, monospace';
  ctx.fillText(value.toFixed(1), -9, 5);
  ctx.restore();
}

function drawGhostReticle(ctx, detPt, truthPt, ageMs, lockColor) {
  if (!detPt.visible) return;
  const size = Math.min(Math.max(12, detPt.scale * 1.9), 44);

  // Dashed error vector from true target to delayed Edge AI ghost box.
  if (truthPt.visible) {
    ctx.save();
    ctx.strokeStyle = yellow;
    ctx.globalAlpha = 0.85;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(truthPt.x, truthPt.y);
    ctx.lineTo(detPt.x, detPt.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = red;
    ctx.beginPath();
    ctx.arc(truthPt.x, truthPt.y, 2.5, 0, tau);
    ctx.fill();
    ctx.restore();
  }

  // Discrete dashed tracking reticle trailing behind true target.
  ctx.save();
  ctx.translate(detPt.x, detPt.y);
  ctx.strokeStyle = lockColor;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([5, 3]);
  ctx.strokeRect(-size, -size * 0.72, size * 2, size * 1.44);
  ctx.setLineDash([]);

  // Corner ticks for crisp military optics readability.
  ctx.lineWidth = 2;
  const tick = Math.min(7, size * 0.4);
  for (let i = 0; i < 4; i++) {
    ctx.save();
    ctx.scale(i % 2 ? -1 : 1, i < 2 ? -1 : 1);
    ctx.beginPath();
    ctx.moveTo(size - tick, size * 0.72);
    ctx.lineTo(size, size * 0.72);
    ctx.lineTo(size, size * 0.72 - tick);
    ctx.stroke();
    ctx.restore();
  }

  if (ageMs !== null) {
    const badge = `-${Math.round(ageMs)}ms`;
    ctx.font = 'bold 10px Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.fillStyle = 'rgba(10, 14, 20, 0.82)';
    ctx.fillRect(-24, size * 0.72 + 4, 48, 14);
    ctx.fillStyle = yellow;
    ctx.fillText(badge, 0, size * 0.72 + 14);
  }
  ctx.restore();
}

function drawLeader(ctx, cardEl, anchor, strokeColor) {
  if (!cardEl || cardEl.hidden || !anchor.visible) return;
  const cw = cardEl.offsetWidth, ch = cardEl.offsetHeight;
  const left = parseFloat(cardEl.style.left) || 0;
  const top = parseFloat(cardEl.style.top) || 0;
  // Connect from the closest edge midpoint of the callout card.
  const cx = Math.max(left, Math.min(left + cw, anchor.x));
  const cy = Math.max(top, Math.min(top + ch, anchor.y));

  ctx.save();
  ctx.strokeStyle = strokeColor;
  ctx.fillStyle = strokeColor;
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  const mx = (cx + anchor.x) * 0.5;
  ctx.quadraticCurveTo(mx, cy, anchor.x, anchor.y);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(anchor.x, anchor.y, 2.8, 0, tau);
  ctx.fill();
  ctx.restore();
}

function placeCard(el, anchor, dx, dy, w, h, enabled) {
  if (!el) return;
  const cw = el.offsetWidth || 190;
  const ch = el.offsetHeight || 96;
  const minX = 14, maxX = w - cw - 14;
  const minY = 74, maxY = h - ch - 120;
  if (!enabled || !anchor.visible || w <= 640) {
    el.hidden = true;
    return;
  }
  let x = anchor.x + dx;
  if (x > maxX) x = anchor.x - Math.abs(dx) - cw;
  x = Math.max(minX, Math.min(maxX, x));
  let y = Math.max(minY, Math.min(maxY, anchor.y + dy - ch * 0.5));
  el.style.left = Math.round(x) + 'px';
  el.style.top = Math.round(y) + 'px';
  el.hidden = false;
}

export function createInstruments(scene) {
  const canvas = byId('instruments');
  const ctx = canvas.getContext('2d');
  const targetCard = byId('target-tag');
  const observerCard = byId('observer-tag');

  return (frame, vision, mode, timing = { fps: 30, latency: 33 }, sandbox = { fovDeg: 160, outcome: 'HIT' }) => {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const ratio = Math.min(devicePixelRatio, 2);
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio);
      canvas.height = Math.round(h * ratio);
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    }
    ctx.clearRect(0, 0, w, h);

    compass(ctx, w, scene.heading());
    altitude(ctx, w, h, frame.observer.y);

    const outOfAngle = frame.inAngle === false && frame.inRange;
    const lockColor = outOfAngle ? red : (vision.inside ? green : '#9be8b0');
    byId('viewport').style.setProperty('--lock', lockColor);

    const phaseText = frame.seekerPhase || (vision.inside ? 'VISION LOCK (OV5647)' : 'SEARCHING / INS APPROACH');
    text('seeker', outOfAngle ? 'SEEKER: OUT OF FOV' : `SEEKER: ${phaseText}`);
    const splash = frame.confirmed && frame.time < (frame.contactTime ?? contactTime) + 2.0;
    const missed = !frame.confirmed && frame.runEnded;
    byId('warning').hidden = (!outOfAngle && !missed) || splash;
    byId('warning').textContent = missed ? 'OUT OF FOV / MISSED' : `OUT OF FOV (${Math.round(sandbox.fovDeg || 160)}° LIMIT)`;
    byId('splash').hidden = !splash;
    text('hud-range', frame.range.toFixed(1) + ' m');
    text('hud-velocity', frame.closing.toFixed(1) + ' m/s');
    text('hud-angle', vision.angle.toFixed(1) + '°');
    text('sample-age', vision.age === null ? '—' : vision.age.toFixed(1) + ' ms');
    text('offset', vision.offset === null ? '—' : vision.offset.toFixed(3) + ' m');

    const truth = scene.project(frame.subject);
    const obs = scene.project(frame.observer);
    const det = vision.detection ? scene.project(vision.detection) : null;

    if (det && det.visible) {
      drawGhostReticle(ctx, det, truth, vision.age, lockColor);
    } else if (truth.visible) {
      // Minimal search reticle when no delayed sample is present.
      ctx.save();
      ctx.translate(truth.x, truth.y);
      ctx.strokeStyle = lockColor;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(0, 0, 20, frame.time * 3, frame.time * 3 + 1.5);
      ctx.stroke();
      ctx.restore();
    }

    const fpsRounded = Math.round(timing.fps);
    const latRounded = Math.round(timing.latency);
    const fovRounded = Math.round(sandbox.fovDeg || 160);

    // Update Interceptor telemetry card rows.
    const maxRangeRounded = Math.round(sandbox.maxVisionRange || 35);
    const obsHtml =
      `<div class="tag-hdr">INTERCEPTOR <span>(XIAO + VISION AI V2)</span></div>` +
      `<div class="tag-row"><span>SPD</span><b>${frame.observerSpeed.toFixed(1)} m/s</b></div>` +
      `<div class="tag-row"><span>RNG</span><b>${frame.range.toFixed(1)} m</b></div>` +
      `<div class="tag-row"><span>TIME</span><b>${frame.time.toFixed(1)} s</b></div>` +
      `<div class="tag-row"><span>LOAD</span><b>${frame.observerLoadG.toFixed(1)} G</b></div>` +
      `<div class="tag-seeker ${outOfAngle ? 'is-alert' : (vision.inside ? '' : 'is-ins')}">${outOfAngle ? `OUT OF FOV (${fovRounded}°)` : phaseText} · ${maxRangeRounded}m</div>`;
    if (observerCard && observerCard.dataset.html !== obsHtml) {
      observerCard.dataset.html = obsHtml;
      observerCard.innerHTML = obsHtml;
    }

    // Update Target telemetry card rows.
    const tgtHtml =
      `<div class="tag-hdr">TARGET <span>(FPV KAMIKAZE)</span></div>` +
      `<div class="tag-row"><span>SPD</span><b>${frame.subjectSpeed.toFixed(1)} m/s</b></div>` +
      `<div class="tag-row"><span>ALT</span><b>${frame.subject.y.toFixed(1)} m</b></div>` +
      `<div class="tag-row"><span>LOAD</span><b>${frame.subjectLoadG.toFixed(1)} G</b></div>` +
      (frame.evading ? `<div class="tag-seeker is-alert">EVADING: ${String(frame.evadeMode || 'JINK').toUpperCase()}</div>` : '');
    if (targetCard && targetCard.dataset.html !== tgtHtml) {
      targetCard.dataset.html = tgtHtml;
      targetCard.innerHTML = tgtHtml;
    }

    const showCards = mode !== 'draw';
    placeCard(observerCard, obs, -210, -56, w, h, showCards && mode !== 'sensor');
    placeCard(targetCard, det && det.visible ? det : truth, 54, -48, w, h, showCards);

    // Keep cards from overlapping on tight angles.
    if (observerCard && targetCard && !observerCard.hidden && !targetCard.hidden) {
      const a = observerCard.getBoundingClientRect();
      const b = targetCard.getBoundingClientRect();
      const overlap = !(a.right < b.left || a.left > b.right || a.bottom < b.top || a.top > b.bottom);
      if (overlap) {
        const shifted = Math.min(h - targetCard.offsetHeight - 120, a.bottom + 12);
        targetCard.style.top = Math.round(shifted) + 'px';
      }
    }

    drawLeader(ctx, observerCard, obs, yellow);
    drawLeader(ctx, targetCard, det && det.visible ? det : truth, red);
  };
}
