const blueLine = '#527e9e';
const redLine = '#9e4b4b';
const hitColor = '#c9b468';
const byId = (id) => document.getElementById(id);

function initCard(el, title) {
  if (!el) return null;
  const hdr = document.createElement('div');
  hdr.className = 'tag-hdr';
  const titleNode = document.createTextNode(title);
  const stateSpan = document.createElement('span');
  hdr.append(titleNode, stateSpan);
  const rows = [0, 1, 2, 3].map(() => {
    const div = document.createElement('div');
    div.className = 'tag-meta';
    return div;
  });
  el.replaceChildren(hdr, ...rows);
  return { el, stateSpan, rows, lastState: '', lastRows: ['', '', '', ''] };
}

function updateCardText(card, stateText, spd, alt, rng, loadG) {
  if (!card) return;
  if (card.lastState !== stateText) {
    card.lastState = stateText;
    card.stateSpan.textContent = stateText;
  }
  const vals = [
    `SPD ${String(Math.round(spd)).padStart(3, ' ')} m/s`,
    `ALT ${String(Math.round(alt)).padStart(3, ' ')} m`,
    `RNG ${String(Math.round(rng)).padStart(3, ' ')} m`,
    `G   ${loadG.toFixed(1).padStart(4, ' ')}`,
  ];
  for (let i = 0; i < 4; i++) {
    if (card.lastRows[i] !== vals[i]) {
      card.lastRows[i] = vals[i];
      card.rows[i].textContent = vals[i];
    }
  }
}

function drawGhostReticle(ctx, detPt, truthPt) {
  if (!detPt.visible) return;
  const size = Math.min(Math.max(8, detPt.scale * 1.4), 24);

  if (truthPt.visible) {
    ctx.save();
    ctx.strokeStyle = '#6b7788';
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(truthPt.x, truthPt.y);
    ctx.lineTo(detPt.x, detPt.y);
    ctx.stroke();
    ctx.restore();
  }

  ctx.save();
  ctx.translate(detPt.x, detPt.y);
  ctx.strokeStyle = '#7b93a8';
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  ctx.strokeRect(-size, -size * 0.75, size * 2, size * 1.5);
  ctx.restore();
}

function drawEventMark(ctx, pt, ageSec, label, color) {
  if (!pt.visible || ageSec < 0 || ageSec > 1.35) return;
  const alpha = Math.max(0, 1 - ageSec / 1.35);
  const r = 8 + ageSec * 32;
  ctx.save();
  ctx.translate(pt.x, pt.y);
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.globalAlpha = alpha;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(0, 0, r, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(-6, 0); ctx.lineTo(6, 0);
  ctx.moveTo(0, -6); ctx.lineTo(0, 6);
  ctx.stroke();
  ctx.font = '11px "JetBrains Mono", Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.fillText(label, 0, -r - 6);
  ctx.restore();
}

function drawLeader(ctx, box, anchor, strokeColor) {
  if (!box || !anchor.visible) return;
  const cx = Math.max(box.x, Math.min(box.x + box.w, anchor.x));
  const cy = Math.max(box.y, Math.min(box.y + box.h, anchor.y));

  ctx.save();
  ctx.strokeStyle = strokeColor;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(anchor.x, anchor.y);
  ctx.stroke();
  ctx.restore();
}

function computeCardBox(card, anchor, dx, dy, w, h, enabled) {
  if (!card || !enabled || !anchor.visible || w <= 480) {
    if (card) card.el.hidden = true;
    return null;
  }
  const cw = card.el.offsetWidth || 118;
  const ch = card.el.offsetHeight || 68;
  const minX = 10, maxX = w - cw - 10;
  const minY = 34, maxY = h - ch - 36;
  let x = anchor.x + dx;
  if (x > maxX) x = anchor.x - Math.abs(dx) - cw;
  x = Math.round(Math.max(minX, Math.min(maxX, x)));
  const y = Math.round(Math.max(minY, Math.min(maxY, anchor.y + dy - ch * 0.5)));
  return { x, y, w: cw, h: ch };
}

function applyCardBox(card, box) {
  if (!card) return;
  if (!box) {
    card.el.hidden = true;
    return;
  }
  card.el.hidden = false;
  card.el.style.transform = `translate3d(${box.x}px, ${box.y}px, 0)`;
}

export function createInstruments(scene) {
  const canvas = byId('instruments');
  const ctx = canvas.getContext('2d');
  const obsCard = initCard(byId('observer-tag'), 'INTERCEPTOR');
  const tgtCard = initCard(byId('target-tag'), 'TARGET');

  return (frame, vision, mode) => {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const ratio = Math.min(devicePixelRatio, 2);
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio);
      canvas.height = Math.round(h * ratio);
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    }
    ctx.clearRect(0, 0, w, h);

    const truth = scene.project(frame.subject);
    const obs = scene.project(frame.observer);
    const det = vision.detection ? scene.project(vision.detection) : null;

    if (det && det.visible && !frame.confirmed && !frame.missed) drawGhostReticle(ctx, det, truth);
    if (frame.confirmed && frame.contactTime != null) {
      drawEventMark(ctx, truth, frame.time - frame.contactTime, 'HIT', hitColor);
    } else if (frame.missed && frame.missTime != null) {
      drawEventMark(ctx, obs, frame.time - frame.missTime, 'MISS', redLine);
    }

    const obsState = frame.confirmed ? ' HIT' : (frame.missed ? ' MISS' : '');
    updateCardText(obsCard, obsState, frame.observerSpeed, frame.observer.y, frame.range, frame.observerLoadG);
    updateCardText(tgtCard, '', frame.subjectSpeed, frame.subject.y, frame.range, frame.subjectLoadG);

    const showCards = mode !== 'draw';
    const tgtAnchor = det && det.visible && !frame.confirmed && !frame.missed ? det : truth;
    const obsBox = computeCardBox(obsCard, obs, -156, 18, w, h, showCards && mode !== 'sensor');
    const tgtBox = computeCardBox(tgtCard, tgtAnchor, 38, -20, w, h, showCards);

    if (obsBox && tgtBox) {
      const gap = 8;
      if (!(obsBox.x + obsBox.w + gap < tgtBox.x || obsBox.x > tgtBox.x + tgtBox.w + gap ||
            obsBox.y + obsBox.h + gap < tgtBox.y || obsBox.y > tgtBox.y + tgtBox.h + gap)) {
        const down = obsBox.y + obsBox.h + gap;
        const up = obsBox.y - tgtBox.h - gap;
        tgtBox.y = (down + tgtBox.h <= h - 36) ? down : Math.max(34, up);
      }
    }

    applyCardBox(obsCard, obsBox);
    applyCardBox(tgtCard, tgtBox);
    drawLeader(ctx, obsBox, obs, frame.confirmed ? hitColor : blueLine);
    drawLeader(ctx, tgtBox, tgtAnchor, redLine);
  };
}
