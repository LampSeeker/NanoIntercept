const blueLine = '#527e9e';
const redLine = '#9e4b4b';
const hitColor = '#c9b468';
const byId = (id) => document.getElementById(id);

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

function drawHitMark(ctx, pt, ageSec) {
  if (!pt.visible || ageSec < 0 || ageSec > 1.35) return;
  const alpha = Math.max(0, 1 - ageSec / 1.35);
  const r = 8 + ageSec * 32;
  ctx.save();
  ctx.translate(pt.x, pt.y);
  ctx.strokeStyle = hitColor;
  ctx.fillStyle = hitColor;
  ctx.globalAlpha = alpha;
  ctx.lineWidth = 1;
  // Expanding 1px contact ring (minimal Tacview intercept mark).
  ctx.beginPath();
  ctx.arc(0, 0, r, 0, Math.PI * 2);
  ctx.stroke();
  // Small crisp cross ticks.
  ctx.beginPath();
  ctx.moveTo(-6, 0); ctx.lineTo(6, 0);
  ctx.moveTo(0, -6); ctx.lineTo(0, 6);
  ctx.stroke();
  ctx.font = '11px "JetBrains Mono", Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.fillText('HIT', 0, -r - 6);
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

function computeCardBox(el, anchor, dx, dy, w, h, enabled) {
  if (!el || !enabled || !anchor.visible || w <= 480) {
    if (el) el.hidden = true;
    return null;
  }
  const cw = el.offsetWidth || 118;
  const ch = el.offsetHeight || 68;
  const minX = 10, maxX = w - cw - 10;
  const minY = 34, maxY = h - ch - 36;
  let x = anchor.x + dx;
  if (x > maxX) x = anchor.x - Math.abs(dx) - cw;
  x = Math.round(Math.max(minX, Math.min(maxX, x)));
  const y = Math.round(Math.max(minY, Math.min(maxY, anchor.y + dy - ch * 0.5)));
  return { x, y, w: cw, h: ch };
}

function applyCardBox(el, box) {
  if (!el) return;
  if (!box) {
    el.hidden = true;
    return;
  }
  el.hidden = false;
  // GPU-composited translate3d prevents Chromium ghost repaint boxes when cards track fast motion.
  el.style.transform = `translate3d(${box.x}px, ${box.y}px, 0)`;
}

export function createInstruments(scene) {
  const canvas = byId('instruments');
  const ctx = canvas.getContext('2d');
  const targetCard = byId('target-tag');
  const observerCard = byId('observer-tag');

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

    if (det && det.visible && !frame.confirmed) drawGhostReticle(ctx, det, truth);
    if (frame.confirmed && frame.contactTime != null) {
      drawHitMark(ctx, truth, frame.time - frame.contactTime);
    }

    const padNum = (v, width = 3) => String(Math.round(v)).padStart(width, ' ');
    const obsState = frame.confirmed ? ' <span>HIT</span>' : '';
    const obsHtml =
      `<div class="tag-hdr">INTERCEPTOR${obsState}</div>` +
      `<div class="tag-meta">SPD ${padNum(frame.observerSpeed)} m/s</div>` +
      `<div class="tag-meta">ALT ${padNum(frame.observer.y)} m</div>` +
      `<div class="tag-meta">RNG ${padNum(frame.range)} m</div>` +
      `<div class="tag-meta">G   ${frame.observerLoadG.toFixed(1).padStart(4, ' ')}</div>`;
    if (observerCard && observerCard.dataset.html !== obsHtml) {
      observerCard.dataset.html = obsHtml;
      observerCard.innerHTML = obsHtml;
    }

    const tgtHtml =
      `<div class="tag-hdr">TARGET</div>` +
      `<div class="tag-meta">SPD ${padNum(frame.subjectSpeed)} m/s</div>` +
      `<div class="tag-meta">ALT ${padNum(frame.subject.y)} m</div>` +
      `<div class="tag-meta">RNG ${padNum(frame.range)} m</div>` +
      `<div class="tag-meta">G   ${frame.subjectLoadG.toFixed(1).padStart(4, ' ')}</div>`;
    if (targetCard && targetCard.dataset.html !== tgtHtml) {
      targetCard.dataset.html = tgtHtml;
      targetCard.innerHTML = tgtHtml;
    }

    const showCards = mode !== 'draw';
    const tgtAnchor = det && det.visible && !frame.confirmed ? det : truth;
    const obsBox = computeCardBox(observerCard, obs, -156, 18, w, h, showCards && mode !== 'sensor');
    const tgtBox = computeCardBox(targetCard, tgtAnchor, 38, -20, w, h, showCards);

    if (obsBox && tgtBox) {
      const gap = 8;
      if (!(obsBox.x + obsBox.w + gap < tgtBox.x || obsBox.x > tgtBox.x + tgtBox.w + gap ||
            obsBox.y + obsBox.h + gap < tgtBox.y || obsBox.y > tgtBox.y + tgtBox.h + gap)) {
        const down = obsBox.y + obsBox.h + gap;
        const up = obsBox.y - tgtBox.h - gap;
        tgtBox.y = (down + tgtBox.h <= h - 36) ? down : Math.max(34, up);
      }
    }

    applyCardBox(observerCard, obsBox);
    applyCardBox(targetCard, tgtBox);
    drawLeader(ctx, obsBox, obs, frame.confirmed ? hitColor : blueLine);
    drawLeader(ctx, tgtBox, tgtAnchor, redLine);
  };
}
