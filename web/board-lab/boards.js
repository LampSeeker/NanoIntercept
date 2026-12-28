// Virtual time in milliseconds. No wall-clock timers or hardware dependencies.
class VisionMock {
  classify(rgb) {
    const [r, g, b] = rgb;
    if (b > 150 && b > r + 60 && b > g + 25) return "SEA";
    if (r > 180 && g > 100 && b < 100) return "DECK";
    return "NONE";
  }
}

class XiaoMock {
  constructor() {
    this.last = null;
    this.received = 0;
  }
  accept(packet, now) {
    if (this.last && packet.id <= this.last.id) return;
    this.last = { ...packet, arrived: now };
    this.received++;
  }
  display(now) {
    if (!this.last) return "WAIT";
    if (now - this.last.arrived >= 1000) return "STALE";
    return this.last.label;
  }
}

class BoardLab {
  constructor() {
    this.vision = new VisionMock();
    this.xiao = new XiaoMock();
    this.now = this.next = this.sent = this.dropped = 0;
    this.delay = 100;
    this.dropEvery = 0;
    this.connected = true;
    this.queue = [];
    this.log = [];
    this.rgb = [46, 137, 243];
  }
  record(message) {
    this.log.unshift((this.now / 1000).toFixed(2) + "s   " + message);
    this.log.length = Math.min(7, this.log.length);
  }
  connect(enabled) {
    this.connected = enabled;
    if (!enabled) {
      this.dropped += this.queue.length;
      this.queue.length = 0;
    }
    this.record(enabled ? "연결 복구" : "연결 끊김 · 대기열 비움");
  }
  advance(ms) {
    const end = this.now + ms;
    while (Math.min(this.next, this.queue[0]?.due ?? Infinity) <= end) {
      if (this.queue.length && this.queue[0].due <= this.next) {
        const p = this.queue.shift();
        this.now = p.due;
        const before = this.xiao.received;
        this.xiao.accept(p, this.now);
        const accepted = before !== this.xiao.received;
        if (!accepted) this.dropped++;
        this.record("#" + p.id + " " + p.label + (accepted ? " 수신" : " 이전 결과 무시"));
      } else {
        this.now = this.next;
        this.next += 200;
        const id = ++this.sent;
        if (!this.connected || (this.dropEvery && id % this.dropEvery === 0)) {
          this.dropped++;
          this.record("#" + id + " 손실");
        } else {
          this.queue.push({id, label: this.vision.classify(this.rgb), due: this.now + this.delay});
          this.queue.sort((a, b) => a.due - b.due);
        }
      }
    }
    this.now = end;
  }
}
if (typeof module !== "undefined") module.exports = {BoardLab};
