import assert from "node:assert/strict";
import { test } from "node:test";
import { Link, Window, readStamp, since } from "../web/measure.js";

const MS = 3000000123;

const pixels = (bits, on = 255, off = 0) => [...bits].flatMap((b) => Array(3).fill(b === "1" ? on : off).concat(255));
const encode = (ms) => {
  const bytes = [ms >>> 24, (ms >>> 16) & 255, (ms >>> 8) & 255, ms & 255];
  bytes.push((bytes.reduce((a, b) => a + b) & 255) ^ 0xa5);
  return bytes.map((b) => b.toString(2).padStart(8, "0")).join("");
};

test("reads a stamp, even with washed-out colours", () => {
  assert.equal(readStamp(pixels(encode(MS))), MS);
  assert.equal(readStamp(pixels(encode(MS), 170, 90)), MS);
  assert.equal(readStamp(pixels(encode(0))), 0);
});

test("a damaged or missing stamp is refused", () => {
  const bits = encode(MS);
  assert.equal(readStamp(pixels((bits[0] === "1" ? "0" : "1") + bits.slice(1))), null);
  assert.equal(readStamp(pixels("0".repeat(40))), null);
  assert.equal(readStamp(pixels("1".repeat(40))), null);
});

test("delay survives the stamp wrapping around", () => {
  assert.equal(since(100, 2 ** 32 * 416 + 150), 50);
  assert.equal(since(2 ** 32 - 10, 2 ** 32 * 416 + 20), 30);
  assert.equal(since(150, 2 ** 32 * 416 + 148), -2);
});

test("percentiles cover only the newest values", () => {
  const w = new Window(100);
  assert.equal(w.percentile(50), null);
  for (let i = 1; i <= 200; i++) w.add(i);
  assert.equal(w.percentile(50), 150);
  assert.equal(w.percentile(95), 195);
});

test("round trips count each command once and find the clock difference", () => {
  const link = new Link();
  assert.equal(link.serverTime(0), null);
  for (let seq = 0; seq < 50; seq++) {
    const t = seq * 20;
    link.onSend(seq, t);
    const wait = seq % 5; // a varying delay on the way there
    link.onReply(seq, 1_000_000 + t + 2 + wait, t + 4 + wait);
    link.onReply(seq, 1_000_000 + t + 22, t + 24); // the same reply again
  }
  assert.equal(link.roundTrip.values.length, 50);
  assert.equal(link.roundTrip.percentile(50), 6);
  assert.ok(Math.abs(link.serverTime(5000) - 1_005_000) < 0.01);
});
