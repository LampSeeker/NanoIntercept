const blueLine = '#527e9e';
const redLine = '#9e4b4b';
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

function drawLeader(ctx, cardEl, anchor, strokeColor) {
  if (!cardEl || cardEl.hidden || !anchor.visible) return;
  const cw = cardEl.offsetWidth, ch = cardEl.offsetHeight;
  const left = parseFloat(cardEl.style.left) || 0;
  const top = parseFloat(cardEl.style.top) || 0;
  const cx = Math.max(left, Math.min(left + cw, anchor.x));
  const cy = Math.max(top, Math.min(top + ch, anchor.y));

  ctx.save();
  ctx.strokeStyle = strokeColor;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(anchor.x, anchor.y);
  ctx.stroke();
  ctx.restore();
}

function placeCard(el, anchor, dx, dy, w, h, enabled) {
  if (!el) return;
  const cw = el.offsetWidth || 118;
  const ch = el.offsetHeight || 68;
  const minX = 10, maxX = w - cw - 10;
  const minY = 34, maxY = h - ch - 36;
  if (!enabled || !anchor.visible || w <= 480) {
    el.hidden = true;
    return;
  }
  let x = anchor.x + dx;
  if (x > maxX) x = anchor.x - Math.abs(dx) - cw;
  x = Math.max(minX, Math.min(maxX, x));
  const y = Math.max(minY, Math.min(maxY, anchor.y + dy - ch * 0.5));
  el.style.left = Math.round(x) + 'px';
  el.style.top = Math.round(y) + 'px';
  el.hidden = false;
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

    if (det && det.visible) drawGhostReticle(ctx, det, truth);

    const padNum = (v, width = 3) => String(Math.round(v)).padStart(width, ' ');
    const obsHtml =
      `<div class="tag-hdr">INTERCEPTOR</div>` +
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
    placeCard(observerCard, obs, -156, 18, w, h, showCards && mode !== 'sensor');
    placeCard(targetCard, det && det.visible ? det : truth, 38, -20, w, h, showCards);

    if (observerCard && targetCard && !observerCard.hidden && !targetCard.hidden) {
      const a = observerCard.getBoundingClientRect();
      const b = targetCard.getBoundingClientRect();
      const gap = 8;
      if (!(a.right + gap < b.left || a.left > b.right + gap || a.bottom + gap < b.top || a.top > b.bottom + gap)) {
        const down = a.bottom + gap;
        const up = a.top - targetCard.offsetHeight - gap;
        targetCard.style.top = Math.round((down + targetCard.offsetHeight <= h - 36) ? down : Math.max(34, up)) + 'px';
      }
    }

    drawLeader(ctx, observerCard, obs, blueLine);
    drawLeader(ctx, targetCard, det && det.visible ? det : truth, redLine);
  };
}
