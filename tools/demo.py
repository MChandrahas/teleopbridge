"""Records docs/demo.mp4: a script presses keys on the real page and packs two groceries.

Run from the project folder: python -m tools.demo
Needs Edge or Chrome. The browser runs without a window, and the webcam stays off.
"""

import asyncio
import base64
import io
import itertools
import json
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import av
import httpx
from PIL import Image
from websockets.asyncio.client import connect

from sim.robot import ITEMS, TOTE_POS

PORT = 8124
URL = f"http://127.0.0.1:{PORT}"
SIZE = (1280, 560)
FPS = 30
OUT = Path(__file__).parent.parent / "docs/demo.mp4"
BROWSERS = [
    "msedge", "google-chrome", "chromium", "chrome",
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
]
KEY_CODES = {"Space": 32, "ShiftLeft": 16, "Escape": 27}


class Page:
    """The little of the Chrome DevTools Protocol that this needs."""

    def __init__(self, ws):
        self._ws, self._ids, self._replies = ws, itertools.count(1), {}
        self.frames: list[tuple[float, bytes]] = []
        self.held: set[str] = set()
        self._reader = asyncio.create_task(self._read())

    async def _read(self):
        async for text in self._ws:
            msg = json.loads(text)
            if "id" in msg:
                self._replies.pop(msg["id"]).set_result(msg)
            elif msg["method"] == "Page.screencastFrame":
                p = msg["params"]
                self.frames.append((p["metadata"]["timestamp"], base64.b64decode(p["data"])))
                asyncio.create_task(self.call("Page.screencastFrameAck", sessionId=p["sessionId"]))

    async def call(self, method, **params):
        number, reply = next(self._ids), asyncio.get_running_loop().create_future()
        self._replies[number] = reply
        await self._ws.send(json.dumps({"id": number, "method": method, "params": params}))
        msg = await reply
        if "error" in msg:
            raise RuntimeError(f"{method}: {msg['error']['message']}")
        return msg["result"]

    async def run(self, script):
        return (await self.call("Runtime.evaluate", expression=script, returnByValue=True))["result"].get("value")

    async def hold(self, *codes):
        """Make exactly these keys be down."""
        for kind, changed in (("keyUp", self.held - set(codes)), ("rawKeyDown", set(codes) - self.held)):
            for code in changed:
                number = KEY_CODES.get(code) or ord(code[-1])
                await self.call("Input.dispatchKeyEvent", type=kind, code=code, windowsVirtualKeyCode=number)
        self.held = set(codes)


async def pack(page, http, item, drop_x):
    name, _, size, (x, y), _ = item
    grasp = 2 * (size[1] if size[2] == 0 else size[2]) - 0.03

    async def go(*goal):
        for _ in range(900):
            pose = (await http.get(f"{URL}/metrics")).json()["state"]["ee_pose"]
            error = [0 if g is None else g - p for g, p in zip(goal, pose)]
            far = max(map(abs, error))
            if far < 0.005:
                return await page.hold("Space")
            pairs = (("KeyW", "KeyS"), ("KeyA", "KeyD"), ("KeyR", "KeyF"))
            keys = [pair[e < 0] for e, pair in zip(error, pairs) if abs(e) > 0.004]
            await page.hold("Space", *keys, *(["ShiftLeft"] if far < 0.025 else []))
            await asyncio.sleep(0.01)
        raise SystemExit(f"FAIL: could not reach {goal} for {name}")

    await go(x, y, 0.17)
    await go(x, y, grasp)
    await page.hold("Space", "KeyC")
    await asyncio.sleep(0.5)
    await go(None, None, 0.24)
    await go(drop_x, float(TOTE_POS[1]), 0.24)
    await go(None, None, max(grasp + 0.03, 0.08))  # lower, and the hand would touch the rim
    await page.hold("Space", "KeyO")
    await asyncio.sleep(0.4)
    await go(None, None, 0.2)


async def sample(page, samples):
    """Read the page's own numbers once a second. Each covers about the last 10 seconds."""
    text = "['#delay', '#overhead .info', '#wrist .info'].map((s) => document.querySelector(s).textContent)"
    while True:
        await asyncio.sleep(1)
        samples.append(await page.run(text))


def report(samples):
    for name, texts in zip(("commands", "overhead", "wrist"), zip(*samples)):
        delays = [tuple(map(int, re.search(r"(\d+) / (\d+) ms", text).groups())) for text in texts]
        rates = [int(found[1]) for text in texts if (found := re.search(r"(\d+) fps", text))]
        middle, high = zip(*delays)
        print(f"{name}: middle delay {min(middle)} to {max(middle)} ms, 95th percentile at worst {max(high)} ms",
              f"{min(rates)} to {max(rates)} fps" if rates else "", sep=", " if rates else "")


def save(frames):
    """Browser frames come at uneven times. Repeat or skip them to get a steady rate."""
    OUT.parent.mkdir(exist_ok=True)
    with av.open(str(OUT), "w", options={"movflags": "faststart"}) as out:
        stream = out.add_stream("libx264", rate=FPS, options={"crf": "23"})
        codec = stream.codec_context
        codec.width, codec.height, codec.pix_fmt = *SIZE, "yuv420p"
        start, i = frames[0][0], 0
        for n in range(int((frames[-1][0] - start) * FPS)):
            while frames[i + 1][0] - start <= n / FPS:
                i += 1
            image = Image.open(io.BytesIO(frames[i][1])).convert("RGB").resize(SIZE)
            out.mux(stream.encode(av.VideoFrame.from_image(image)))
        out.mux(stream.encode())
    return (n + 1) / FPS


async def record(profile):
    port_file = Path(profile) / "DevToolsActivePort"
    async with httpx.AsyncClient(timeout=10) as http:
        for _ in range(200):
            await asyncio.sleep(0.1)
            try:
                if port_file.exists() and (await http.get(f"{URL}/metrics")).json()["state"]:
                    break
            except httpx.TransportError:
                pass
        port = port_file.read_text().split()[0]
        tabs = (await http.get(f"http://127.0.0.1:{port}/json")).json()
        tab = next(t for t in tabs if t["type"] == "page")
        async with connect(tab["webSocketDebuggerUrl"], max_size=None) as ws:
            page = Page(ws)
            await page.call("Page.enable")
            await page.call("Emulation.setDeviceMetricsOverride", width=SIZE[0], height=SIZE[1], deviceScaleFactor=1, mobile=False)
            await page.call("Page.navigate", url=URL)
            await asyncio.sleep(5)
            await page.call("Page.startScreencast", format="jpeg", quality=90, maxWidth=SIZE[0], maxHeight=SIZE[1])
            await asyncio.sleep(1)
            sampler = asyncio.create_task(sample(page, samples := []))
            await page.hold("Space")
            by_name = {item[0]: item for item in ITEMS}
            for name, side in (("soup_can", -0.07), ("tea", 0.07)):  # next to each other
                await pack(page, http, by_name[name], float(TOTE_POS[0]) + side)
            await page.hold()
            await asyncio.sleep(1.5)
            await page.call("Page.stopScreencast")
            sampler.cancel()
            page._reader.cancel()
            packed = (await http.get(f"{URL}/metrics")).json()["state"]["items_packed"]
            return page.frames, samples, packed


def main():
    browser = next((path for path in map(shutil.which, BROWSERS) if path), None)
    if not browser:
        raise SystemExit("FAIL: no Edge or Chrome found")
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as profile:
        programs = [
            subprocess.Popen([sys.executable, "-m", "server.app", "--port", str(PORT)], stderr=subprocess.DEVNULL),
            subprocess.Popen([browser, "--headless=new", "--remote-debugging-port=0", f"--user-data-dir={profile}",
                              "--no-first-run", "about:blank"], stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL),
        ]
        try:
            frames, samples, packed = asyncio.run(record(profile))
        finally:
            for program in programs:
                program.terminate()
                program.wait(timeout=10)
    seconds = save(frames)
    print(f"packed {packed} of 2, {seconds:.0f} s, {len(frames) / seconds:.0f} page pictures a second")
    report(samples)
    print(f"saved {OUT} ({OUT.stat().st_size / 1e6:.1f} MB)")
    sys.exit(packed != 2)


if __name__ == "__main__":
    main()
