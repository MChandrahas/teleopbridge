// Turns the keyboard or a gamepad into one command. No page code here, so it can be tested alone.

export const MAX_SPEED = 0.25; // m/s, also enforced by the server
export const MAX_YAW = 1.0; // rad/s
export const DEAD_ZONE = 0.1;
const KEY_SPEED = 0.15; // a key is all or nothing, so stay below full speed
const SLOW = 0.3;

const STOPPED = { deadman: false, vel: { x: 0, y: 0, z: 0, yaw: 0 }, gripper: "hold", estop: false };

export const KEYS = new Set([
  "Space", "KeyW", "KeyA", "KeyS", "KeyD", "KeyR", "KeyF", "KeyQ", "KeyE", "KeyO", "KeyC",
  "ShiftLeft", "ShiftRight", "Escape",
]);

/** Zero inside the dead zone, then rising smoothly from zero to full. */
export function deadZone(value) {
  const size = Math.abs(value);
  if (!(size > DEAD_ZONE)) return 0;
  return Math.sign(value) * Math.min(1, (size - DEAD_ZONE) / (1 - DEAD_ZONE));
}

/** @param {Set<string>} held KeyboardEvent.code of every key that is down */
export function fromKeys(held) {
  const estop = held.has("Escape");
  if (!held.has("Space") || estop) return { ...STOPPED, estop };
  const axis = (plus, minus) => held.has(plus) - held.has(minus);
  const slow = held.has("ShiftLeft") || held.has("ShiftRight") ? SLOW : 1;
  const [x, y, z] = [axis("KeyW", "KeyS"), axis("KeyA", "KeyD"), axis("KeyR", "KeyF")];
  const scale = (KEY_SPEED * slow) / Math.max(1, Math.hypot(x, y, z)); // diagonals are not faster
  return {
    deadman: true,
    vel: { x: x * scale, y: y * scale, z: z * scale, yaw: axis("KeyQ", "KeyE") * MAX_YAW * slow },
    gripper: held.has("KeyC") ? "close" : held.has("KeyO") ? "open" : "hold",
    estop: false,
  };
}

/** Standard layout: LB deadman, left stick X/Y, right stick Z and yaw, RT close, LT open, B e-stop. */
export function fromPad(pad) {
  const down = (i) => (pad.buttons[i]?.value ?? 0) > 0.5;
  const estop = down(1);
  if (!down(4) || estop) return { ...STOPPED, estop };
  const axis = (i) => -deadZone(pad.axes[i] ?? 0) || 0; // up and left are negative on a stick
  const [x, y, z] = [axis(1), axis(0), axis(3)];
  const scale = MAX_SPEED / Math.max(1, Math.hypot(x, y, z));
  return {
    deadman: true,
    vel: { x: x * scale, y: y * scale, z: z * scale, yaw: axis(2) * MAX_YAW },
    gripper: down(7) ? "close" : down(6) ? "open" : "hold",
    estop: false,
  };
}
