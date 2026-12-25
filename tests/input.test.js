// Run with: node --test tests/
import assert from "node:assert/strict";
import { test } from "node:test";
import { MAX_SPEED, deadZone, fromKeys, fromPad } from "../web/input.js";

const pad = (axes, pressed = [4]) => ({
  axes,
  buttons: Array.from({ length: 17 }, (_, i) => ({ value: pressed.includes(i) ? 1 : 0 })),
});
const speed = ({ x, y, z }) => Math.hypot(x, y, z);

test("a stick at rest gives exactly zero, and there is no jump at the edge of the dead zone", () => {
  for (const v of [0, 0.1, -0.1, 0.05, NaN]) assert.equal(deadZone(v), 0);
  assert.ok(deadZone(0.101) < 0.01);
  assert.equal(deadZone(1), 1);
  assert.equal(deadZone(-1), -1);
  assert.deepEqual(fromPad(pad([0.09, -0.09, 0.05, -0.02])).vel, { x: 0, y: 0, z: 0, yaw: 0 });
});

test("nothing moves without the deadman", () => {
  assert.equal(speed(fromPad(pad([1, 1, 1, 1], [])).vel), 0);
  assert.equal(speed(fromKeys(new Set(["KeyW", "KeyC"])).vel), 0);
  assert.equal(fromKeys(new Set(["KeyC"])).gripper, "hold");
});

test("speed stays under the cap in every direction", () => {
  assert.ok(speed(fromPad(pad([1, 1, 1, 1])).vel) <= MAX_SPEED + 1e-9);
  assert.ok(speed(fromKeys(new Set(["Space", "KeyW", "KeyA", "KeyR"])).vel) <= MAX_SPEED);
});

test("directions: forward +x, left +y, up +z", () => {
  assert.ok(fromPad(pad([0, -1, 0, 0])).vel.x > 0);
  assert.ok(fromPad(pad([-1, 0, 0, 0])).vel.y > 0);
  assert.ok(fromPad(pad([0, 0, 0, -1])).vel.z > 0);
  assert.ok(fromKeys(new Set(["Space", "KeyW"])).vel.x > 0);
  assert.ok(fromKeys(new Set(["Space", "KeyA"])).vel.y > 0);
  assert.ok(fromKeys(new Set(["Space", "KeyR"])).vel.z > 0);
});

test("e-stop beats the deadman", () => {
  for (const c of [fromPad(pad([1, 1, 1, 1], [1, 4])), fromKeys(new Set(["Space", "KeyW", "Escape"]))]) {
    assert.equal(c.estop, true);
    assert.equal(c.deadman, false);
    assert.equal(speed(c.vel), 0);
  }
});
