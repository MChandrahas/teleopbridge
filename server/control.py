"""Message format, safety rules and the 50 Hz loop. Nothing here knows about the web server."""

import logging
import math
import threading
import time
from collections import deque
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, TypeAdapter

from sim.robot import DT

log = logging.getLogger("teleop")

MAX_SPEED = 0.25  # m/s
MAX_YAW_RATE = 1.0  # rad/s
STALE_MS = 100
# The arm must be still 200 ms after the last valid command. Tripping at 120 ms leaves
# time for one 20 ms cycle and for the arm to slow down.
WATCHDOG_MS = 120
STILL = 0.01  # m/s, slower than this counts as stopped


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


class Velocity(_Strict):
    x: float
    y: float
    z: float
    yaw: float


class Command(_Strict):
    v: Literal[1]
    type: Literal["cmd"]
    session: str = Field(max_length=64)
    seq: int = Field(ge=0)
    t_client_ms: float
    deadman: bool
    vel: Velocity
    gripper: Literal["open", "close", "hold"]


class Event(_Strict):
    v: Literal[1]
    type: Literal["event"]
    name: Literal["estop", "estop_reset"]
    t_ms: float


parse_message = TypeAdapter(Annotated[Command | Event, Field(discriminator="type")]).validate_json


def now_ms() -> float:
    return time.perf_counter() * 1000


_EPOCH_MS = time.time() * 1000 - now_ms()


def wall_ms() -> float:
    """Time of day that never jumps. time.time() only moves every 16 ms on Windows."""
    return _EPOCH_MS + now_ms()


class Controller:
    """Decides what the arm may do. Modes: IDLE, ACTIVE, SAFE_STOP, ESTOP.

    The arm moves only in ACTIVE, and ACTIVE needs a fresh deadman press: after a lost link,
    an e-stop or a reconnect, the operator has to let go and press again.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self.mode = "IDLE"
        self.last_seq = -1
        self.last_valid = None
        self.dropped = {"stale": 0, "out_of_order": 0, "malformed": 0}
        self._stop_moving()
        self.connect()

    def _stop_moving(self):
        self._armed = False
        self._vel, self._yaw_rate, self._gripper = (0.0, 0.0, 0.0), 0.0, "hold"

    def connect(self):
        """A new operator link. Clocks and sequence numbers start over; an e-stop stays latched."""
        with self._lock:
            self.last_seq = -1
            self._clock_offset = math.inf
            self._stop_moving()
            if self.mode == "ACTIVE":
                self.mode = "SAFE_STOP"

    def command(self, cmd: Command, now: float) -> str | None:
        """Take one command. Returns why it was dropped, or None if it was accepted."""
        with self._lock:
            if cmd.seq <= self.last_seq:
                self.dropped["out_of_order"] += 1
                return "out_of_order"
            self.last_seq = cmd.seq
            # The two clocks need not agree. The fastest delivery seen so far is taken as zero
            # delay, so "age" is how much later than that this command arrived.
            offset = now - cmd.t_client_ms
            self._clock_offset = min(self._clock_offset, offset)
            if offset - self._clock_offset > STALE_MS:
                self.dropped["stale"] += 1
                return "stale"

            self.last_valid = now
            if self.mode == "ESTOP":
                return None
            if not cmd.deadman:
                self._stop_moving()
                self._armed = True
                self.mode = "IDLE"
            elif self._armed:
                self.mode = "ACTIVE"
                v = cmd.vel
                speed = math.hypot(v.x, v.y, v.z)
                scale = min(1.0, MAX_SPEED / speed) if speed else 0.0
                self._vel = (v.x * scale, v.y * scale, v.z * scale)
                self._yaw_rate = max(-MAX_YAW_RATE, min(MAX_YAW_RATE, v.yaw))
                self._gripper = cmd.gripper
            return None

    def estop(self):
        with self._lock:
            self._stop_moving()
            self.mode = "ESTOP"

    def reset_estop(self):
        with self._lock:
            if self.mode == "ESTOP":
                self.mode = "SAFE_STOP"

    def tick(self, now: float):
        """Called every cycle. Returns (velocity, yaw rate, gripper) that are safe to apply."""
        with self._lock:
            if self.mode != "ESTOP" and self.last_valid is not None and now - self.last_valid > WATCHDOG_MS:
                self._stop_moving()
                self.mode = "SAFE_STOP"
            return self._vel, self._yaw_rate, self._gripper


class ControlLoop:
    """Runs the controller and the robot together at 50 Hz in its own thread."""

    def __init__(self, robot):
        self.robot = robot
        self.controller = Controller()
        self.state = {}
        self.on_cycle = lambda: None  # called after every cycle, from the control thread
        self.stops_ms = deque(maxlen=1000)  # last valid command to arm still, per watchdog stop
        self.cycle_ms = deque(maxlen=3000)  # the last minute of cycle lengths
        self._reset = threading.Event()
        self._quit = threading.Event()
        self._thread = threading.Thread(target=self._run, name="control", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._quit.set()
        self._thread.join(timeout=2)

    def reset_scene(self):
        self._reset.set()

    def _run(self):
        ctl, robot = self.controller, self.robot
        previous_mode, stop_began, pose = ctl.mode, None, robot.pose()
        started = due = time.perf_counter()
        while not self._quit.is_set():
            if self._reset.is_set():
                self._reset.clear()
                ctl.connect()  # the arm jumps home, so ask for a fresh deadman press
                robot.reset()
                pose, stop_began = robot.pose(), None

            vel, yaw_rate, gripper = ctl.tick(now_ms())
            mode = ctl.mode
            robot.step(vel, yaw_rate, gripper)
            last_pose, pose = pose, robot.pose()

            if mode == "SAFE_STOP" and previous_mode == "ACTIVE":
                stop_began = ctl.last_valid
            elif mode != "SAFE_STOP":
                stop_began = None
            if stop_began is not None and math.dist(pose[:3], last_pose[:3]) / DT < STILL:
                self.stops_ms.append(now_ms() - stop_began)
                stop_began = None
            previous_mode = mode

            self.state = {
                "v": 1, "type": "state", "seq_ack": ctl.last_seq, "t_server_ms": wall_ms(),
                "mode": mode, "ee_pose": [round(p, 4) for p in pose],
                "gripper": round(robot.gripper_opening(), 3), "items_packed": robot.items_packed(),
            }
            self.on_cycle()

            due += DT
            wait = due - time.perf_counter()
            if wait > 0:
                time.sleep(wait)
            else:
                due = time.perf_counter()  # fell behind: carry on from here, do not rush to catch up
            ended = time.perf_counter()
            self.cycle_ms.append((ended - started) * 1000)
            started = ended
