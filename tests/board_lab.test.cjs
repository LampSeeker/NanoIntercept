const {test} = require('node:test');
const assert = require('node:assert/strict');
const {BoardLab} = require('../web/board-lab/boards.js');

test('sampled color is preserved in transit', () => {
  const lab = new BoardLab();
  lab.advance(99);
  assert.equal(lab.xiao.display(99), 'WAIT');
  lab.rgb = [244, 170, 44];
  lab.advance(1);
  assert.equal(lab.xiao.display(100), 'SEA');
  lab.advance(200);
  assert.equal(lab.xiao.display(300), 'DECK');
  lab.rgb = [90, 90, 90];
  lab.advance(200);
  assert.equal(lab.xiao.display(500), 'NONE');
});
test('disconnect flushes pending results and clears stale display', () => {
  const lab = new BoardLab();
  lab.advance(220);
  lab.connect(false);
  assert.equal(lab.queue.length, 0);
  lab.advance(879);
  assert.equal(lab.xiao.display(lab.now), 'SEA');
  lab.advance(1);
  assert.equal(lab.xiao.display(lab.now), 'STALE');
  lab.connect(true);
  lab.advance(200);
  assert.equal(lab.xiao.display(lab.now), 'SEA');
});
test('every third sample dropped, including with zero latency', () => {
  const lab = new BoardLab();
  lab.dropEvery = 3;
  lab.delay = 0;
  lab.advance(1000);
  assert.deepEqual([lab.sent, lab.dropped, lab.xiao.received], [6, 2, 4]);
});
test('out-of-order results do not overwrite newer samples', () => {
  const lab = new BoardLab();
  lab.delay = 350;
  lab.advance(100);
  lab.delay = 0;
  lab.rgb = [240, 170, 40];
  lab.advance(250);
  assert.equal(lab.xiao.display(lab.now), 'DECK');
  assert.equal(lab.dropped, 1);
});
