// Delay numbers. No page code here, so it can be tested alone.

const WRAP = 2 ** 32;
export const STAMP_BITS = 40; // must match video/feeds.py

/** Reads the capture time from one row of pixels, one RGBA pixel per block. Null if damaged. */
export function readStamp(rgba) {
  const bytes = [0, 0, 0, 0, 0];
  for (let i = 0; i < STAMP_BITS; i++) {
    if (rgba[i * 4] + rgba[i * 4 + 1] + rgba[i * 4 + 2] > 381) bytes[i >> 3] |= 128 >> (i & 7);
  }
  const [a, b, c, d, check] = bytes;
  if ((((a + b + c + d) & 255) ^ 0xa5) !== check) return null;
  return ((a << 24) | (b << 16) | (c << 8) | d) >>> 0;
}

/** Milliseconds from a stamp (which wraps every 49 days) to a full time in ms. */
export function since(stamp, time) {
  const gap = (((time - stamp) % WRAP) + WRAP) % WRAP;
  return gap > WRAP / 2 ? gap - WRAP : gap;
}

/** The last `size` numbers, and their percentiles. */
export class Window {
  constructor(size) {
    this.size = size;
    this.values = [];
  }
  add(value) {
    if (this.values.push(value) > this.size) this.values.shift();
  }
  percentile(p) {
    if (!this.values.length) return null;
    const sorted = [...this.values].sort((x, y) => x - y);
    return sorted[Math.floor((p / 100) * (sorted.length - 1))];
  }
}

/** Times commands by the server's replies, and works out how far apart the two clocks are. */
export class Link {
  constructor() {
    this.sent = new Map();
    this.roundTrip = new Window(500); // 10 s of commands
    this.best = []; // recent [round trip, clock offset], the fastest being the most accurate
  }
  onSend(seq, time) {
    this.sent.set(seq, time);
    if (this.sent.size > 500) this.sent.delete(this.sent.keys().next().value);
  }
  onReply(seq, serverTime, time) {
    const sentAt = this.sent.get(seq);
    if (sentAt === undefined) return; // this reply was already counted
    for (const old of this.sent.keys()) if (old <= seq) this.sent.delete(old);
    const trip = time - sentAt;
    this.roundTrip.add(trip);
    if (this.best.push([trip, serverTime - (sentAt + time) / 2]) > 500) this.best.shift();
  }
  /** What the server's clock shows at this page time, or null before the first reply. */
  serverTime(time) {
    if (!this.best.length) return null;
    return time + this.best.reduce((a, b) => (b[0] < a[0] ? b : a))[1];
  }
}
