// Picks a resolution scale from frame intervals (ms). It starts at full resolution, goes down only
// when frames run late, and undoes a step that does not help, such as under a browser's 30 fps cap.
export function createQuality() {
  let scale = 1, ceiling = 1, total = 0, frames = 0, late = 0, good = 0, before = 0, raised = false, fixed = false;
  return (interval) => {
    if (fixed || interval > 250) return scale; // over 250 ms: a hidden tab or a one-off stall
    total += interval;
    if (++frames < 40) return scale;
    const mean = total / frames;
    total = frames = 0;
    if (before && mean > before * .93) {
      fixed = true;
      return scale = Math.min(1, scale / .8);
    }
    before = 0;
    late = mean > 21 ? late + 1 : 0;
    good = late ? 0 : good + 1;
    if (late === 2 && scale > .5) {
      if (raised) ceiling = scale * .8;
      before = mean;
      late = 0;
      raised = false;
      scale = Math.max(.5, scale * .8);
    } else if (good === 25 && scale < ceiling) {
      good = 0;
      raised = true;
      scale = Math.min(ceiling, scale / .8);
    }
    return scale;
  };
}
