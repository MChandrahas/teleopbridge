"""Camera feeds: where frames come from, and how each frame carries the time it was taken."""

import asyncio
import logging
import sys
import threading
import time
from contextlib import contextmanager

import av
import mujoco
import numpy as np

log = logging.getLogger("teleop")

WIDTH, HEIGHT, FPS = 640, 480, 30
# A strip of black and white blocks under the picture holds the capture time, so the page can
# measure delay from the exact frame on screen. The page crops the strip off.
STRIP = 16
BITS = 40  # 32 for milliseconds, 8 for a checksum; one block is 16x16 pixels


def _checksum(ms: int) -> int:
    return (sum(ms.to_bytes(4, "big")) & 0xFF) ^ 0xA5


def stamp(image: np.ndarray, t_ms: float) -> np.ndarray:
    """Return the picture with its capture time added underneath."""
    ms = int(t_ms) % 2**32
    value = ms << 8 | _checksum(ms)
    bits = np.array([value >> (BITS - 1 - i) & 1 for i in range(BITS)], np.uint8) * 255
    strip = np.repeat(np.repeat(bits, WIDTH // BITS)[None, :], STRIP, axis=0)
    return np.concatenate([image, np.repeat(strip[:, :, None], 3, axis=2)])


def read_stamp(image: np.ndarray) -> int | None:
    """The capture time in ms modulo 2**32, or None if the strip is damaged."""
    block = WIDTH // BITS
    bits = image[HEIGHT + STRIP // 2, block // 2 :: block].mean(axis=1) > 127
    value = int("".join("1" if b else "0" for b in bits), 2)
    ms = value >> 8
    return ms if value & 0xFF == _checksum(ms) else None


CAMERA_ERRORS = (av.FFmpegError, OSError, ValueError)


class Pulse:
    """Lets any thread wake every coroutine that is waiting."""

    def __init__(self):
        self._event = asyncio.Event()
        self._aio = None

    def bind(self, aio: asyncio.AbstractEventLoop):
        self._aio = aio

    def fire(self):
        if self._aio is not None:
            self._aio.call_soon_threadsafe(self._wake)

    def _wake(self):
        self._event.set()
        self._event = asyncio.Event()

    async def wait(self):
        await self._event.wait()


class Feed:
    """The newest frame of one camera. Slow viewers skip frames instead of falling behind."""

    def __init__(self):
        self.frame: np.ndarray | None = None
        self.t_ms = 0.0
        self.viewers = 0  # changed only on the event loop
        self.pulse = Pulse()

    def publish(self, image: np.ndarray, t_ms: float):
        self.frame, self.t_ms = stamp(image, t_ms), t_ms
        self.pulse.fire()

    @contextmanager
    def watch(self):
        self.viewers += 1
        try:
            yield self
        finally:
            self.viewers -= 1


class RobotCameras:
    """Draws the simulated cameras, only while somebody is watching."""

    def __init__(self, robot, feeds: dict[str, Feed], clock):
        self._robot, self._feeds, self._clock = robot, feeds, clock
        self._quit = threading.Event()
        self._thread = threading.Thread(target=self._run, name="cameras", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._quit.set()
        self._thread.join(timeout=2)

    def _run(self):
        renderer = mujoco.Renderer(self._robot.model, HEIGHT, WIDTH)
        due = time.perf_counter()
        while not self._quit.is_set():
            for name, feed in self._feeds.items():
                if not feed.viewers:
                    continue
                with self._robot.lock:
                    renderer.update_scene(self._robot.data, name)
                    t_ms = self._clock()
                # Shadows show how high the gripper is, but they double the drawing time.
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = name == "overhead"
                feed.publish(renderer.render(), t_ms)
            due = max(due + 1 / FPS, time.perf_counter())
            time.sleep(due - time.perf_counter() if due > time.perf_counter() else 0)
        renderer.close()


def find_webcam() -> tuple[str, str]:
    """FFmpeg input format and device name of the first camera."""
    if sys.platform != "win32":
        return "v4l2", "/dev/video0"
    for device in av.device.enumerate_input_devices("dshow"):
        if "video" in device.media_types:
            return "dshow", f"video={device.description}"
    raise OSError("no webcam found")


class Webcam:
    """A real camera. It is on only between start() and the moment the last viewer leaves."""

    def __init__(self, feed: Feed, clock, source: tuple[str, str] | None = None):
        self._feed, self._clock, self._source = feed, clock, source
        self._lock = threading.Lock()
        self._quit = threading.Event()
        self._thread: threading.Thread | None = None
        self._opened: threading.Event | None = None
        self._error: Exception | None = None

    @property
    def on(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self):
        """Open the camera and wait until it is open. Raises OSError if it cannot be used."""
        with self._lock:
            if self.on and not self._quit.is_set():
                return
            if self._thread is not None:
                self._thread.join(timeout=5)
            self._quit.clear()
            self._opened, self._error = threading.Event(), None
            self._thread = threading.Thread(target=self._run, name="webcam", daemon=True)
            self._thread.start()
            if not self._opened.wait(timeout=10):
                self._quit.set()
                raise OSError("the webcam did not respond")
            if self._error is not None:
                raise OSError(f"could not open the webcam: {self._error}") from self._error

    def stop(self):
        self._quit.set()

    def _run(self):
        try:  # opened, read and closed on one thread, as Windows cameras require
            fmt, name = self._source or find_webcam()
            options = {"video_size": f"{WIDTH}x{HEIGHT}", "framerate": str(FPS)} if fmt != "lavfi" else {}
            container = av.open(name, format=fmt, options=options)
        except CAMERA_ERRORS as error:
            self._error = error
            self._opened.set()
            return
        self._opened.set()
        with container:
            try:
                for frame in container.decode(video=0):
                    if self._quit.is_set():
                        break
                    t_ms = self._clock()
                    self._feed.publish(frame.to_ndarray(format="rgb24", width=WIDTH, height=HEIGHT), t_ms)
            except CAMERA_ERRORS as error:
                log.warning("webcam stopped: %s", error)
