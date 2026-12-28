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
  const cx = Math.max(left, Math.min(left + cw, anchor.x));
  const cy = Math.max(top, Math.min(top + ch, anchor.y));

  ctx.save();
  ctx.strokeStyle = strokeColor;
  ctx.fillStyle = strokeColor;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(anchor.x, anchor.y);
  ctx.stroke();

  // Tiny crisp arrow tip pointing at the unit anchor.
  const ang = Math.atan2(anchor.y - cy, anchor.x - cx);
  const len = 6;
  ctx.beginPath();
  ctx.moveTo(anchor.x, anchor.y);
  ctx.lineTo(anchor.x - len * Math.cos(ang - 0.42), anchor.y - len * Math.sin(ang - 0.42));
  ctx.lineTo(anchor.x - len * Math.cos(ang + 0.42), anchor.y - len * Math.sin(ang + 0.42));
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function placeCard(el, anchor, dx, dy, w, h, enabled) {
  if (!el) return;
  const cw = el.offsetWidth || 130;
  const ch = el.offsetHeight || 66;
  const minX = 10, maxX = w - cw - 10;
  const minY = 38, maxY = h - ch - 44;
  if (!enabled || !anchor.visible || w <= 560) {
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

    // Keep viewport 90%+ clean: no top compass/altitude bars or game banners.
    const outOfAngle = frame.inAngle === false && frame.inRange;
    const lockColor = outOfAngle ? red : (vision.inside ? green : '#4ade80');
    byId('viewport').style.setProperty('--lock', lockColor);

    const phaseText = frame.seekerPhase || (vision.inside ? 'LOCK' : 'INS');
    text('seeker', outOfAngle ? 'OUT OF FOV' : phaseText);
    byId('warning').hidden = true;
    byId('splash').hidden = true;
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

    // Compact Tacview monospace telemetry tags (ID / SPD / ALT / RNG / G).
    const obsState = frame.confirmed ? 'INTCPT' : (outOfAngle ? `FOV ${fovRounded}°` : (vision.inside ? 'LOCK' : 'INS'));
    const obsHtml =
      `<div class="tag-hdr">INT-1 <span>${obsState}</span></div>` +
      `<div class="tag-meta">SPD ${frame.observerSpeed.toFixed(0)} m/s</div>` +
      `<div class="tag-meta">ALT ${frame.observer.y.toFixed(0)} m</div>` +
      `<div class="tag-meta">RNG ${frame.range.toFixed(0)} m</div>` +
      `<div class="tag-meta">G   ${frame.observerLoadG.toFixed(1)}</div>`;
    if (observerCard && observerCard.dataset.html !== obsHtml) {
      observerCard.dataset.html = obsHtml;
      observerCard.innerHTML = obsHtml;
    }

    const tgtHtml =
      `<div class="tag-hdr">TGT-1</div>` +
      `<div class="tag-meta">SPD ${frame.subjectSpeed.toFixed(0)} m/s</div>` +
      `<div class="tag-meta">ALT ${frame.subject.y.toFixed(0)} m</div>` +
      `<div class="tag-meta">RNG ${frame.range.toFixed(0)} m</div>` +
      `<div class="tag-meta">G   ${frame.subjectLoadG.toFixed(1)}</div>`;
    if (targetCard && targetCard.dataset.html !== tgtHtml) {
      targetCard.dataset.html = tgtHtml;
      targetCard.innerHTML = tgtHtml;
    }

    const showCards = mode !== 'draw';
    placeCard(observerCard, obs, -165, 16, w, h, showCards && mode !== 'sensor');
    placeCard(targetCard, det && det.visible ? det : truth, 42, -18, w, h, showCards);

    // Simple 2D overlap avoidance so floating labels never collide.
    if (observerCard && targetCard && !observerCard.hidden && !targetCard.hidden) {
      const a = observerCard.getBoundingClientRect();
      const b = targetCard.getBoundingClientRect();
      const pad = 8;
      if (!(a.right + pad < b.left || a.left > b.right + pad || a.bottom + pad < b.top || a.top > b.bottom + pad)) {
        const down = a.bottom + pad;
        const up = a.top - targetCard.offsetHeight - pad;
        const targetTop = (down + targetCard.offsetHeight <= h - 40) ? down : Math.max(38, up);
        targetCard.style.top = Math.round(targetTop) + 'px';
      }
    }

    drawLeader(ctx, observerCard, obs, '#4ea8de');
    drawLeader(ctx, targetCard, det && det.visible ? det : truth, '#e04848');
  };
}
