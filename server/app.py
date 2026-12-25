"""Web server: operator page, one WebSocket for commands and state, and the camera streams.

Run from the project folder: python -m server.app
"""

import argparse
import asyncio
import io
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Literal
from urllib.parse import urlsplit

import uvicorn
from fastapi import Depends, FastAPI, HTTPException, WebSocket, WebSocketDisconnect, WebSocketException
from fastapi.requests import HTTPConnection
from fastapi.responses import StreamingResponse
from fastapi.staticfiles import StaticFiles
from PIL import Image
from pydantic import BaseModel, Field, ValidationError

from server.control import ControlLoop, log, now_ms, parse_message, wall_ms
from sim.robot import SimRobot
from video import webrtc
from video.feeds import HEIGHT, Feed, Pulse, RobotCameras, Webcam

TAKEN_OVER = 4000  # WebSocket close code: another page took control

loop = ControlLoop(SimRobot())
feeds = {name: Feed() for name in ("overhead", "wrist", "webcam")}
robot_cameras = RobotCameras(loop.robot, {n: feeds[n] for n in ("overhead", "wrist")}, wall_ms)
webcam = Webcam(feeds["webcam"], wall_ms)
new_state = Pulse()
operator: WebSocket | None = None


@asynccontextmanager
async def lifespan(_app):
    aio = asyncio.get_running_loop()
    for pulse in (new_state, *(feed.pulse for feed in feeds.values())):
        pulse.bind(aio)
    loop.on_cycle = new_state.fire
    loop.start()
    robot_cameras.start()
    yield
    webcam.stop()
    await webrtc.close_all()
    robot_cameras.stop()
    loop.stop()


def same_origin(connection: HTTPConnection):
    """Keep other websites open in the same browser away from the arm and the webcam."""
    origin = connection.headers.get("origin")
    if origin and urlsplit(origin).netloc != connection.headers.get("host"):
        if connection.scope["type"] == "websocket":
            raise WebSocketException(1008)
        raise HTTPException(403, "wrong origin")


OwnPageOnly = Depends(same_origin)
app = FastAPI(title="TeleopBridge", lifespan=lifespan)


async def send_state(ws: WebSocket):
    """Every cycle, not 20 times a second: the page times commands by these replies."""
    while True:
        await new_state.wait()
        await ws.send_json(loop.state)


@app.websocket("/ws", dependencies=[OwnPageOnly])
async def teleop(ws: WebSocket):
    global operator
    await ws.accept()
    previous, operator = operator, ws
    ctl = loop.controller
    ctl.connect()
    webcam.stop()  # it belongs to the operator who turned it on
    if previous is not None:  # one operator at a time: the newest page wins
        try:
            await previous.close(TAKEN_OVER)
        except RuntimeError:
            pass  # it was already closing

    sender = asyncio.create_task(send_state(ws))
    try:
        while True:
            text = await ws.receive_text()
            if operator is not ws:
                break
            try:
                msg = parse_message(text)
            except ValidationError as error:
                ctl.dropped["malformed"] += 1
                log.warning("rejected message: %s", error.errors(include_url=False, include_input=False)[:3])
                continue
            if msg.type == "cmd":
                ctl.command(msg, now_ms())
            elif msg.name == "estop":
                ctl.estop()
            else:
                ctl.reset_estop()
    except (WebSocketDisconnect, KeyError):  # KeyError: a binary frame, which this protocol never uses
        pass
    finally:
        sender.cancel()
        if operator is ws:
            operator = None
            webcam.stop()
        # No stop call for the arm here on purpose: the watchdog covers a lost link
        # whether or not it closes cleanly.


class Offer(BaseModel):
    camera: Literal["overhead", "wrist", "webcam"]
    sdp: Annotated[str, Field(max_length=20_000)]


@app.post("/webrtc/offer", dependencies=[OwnPageOnly])
async def offer(offer: Offer):
    is_webcam = offer.camera == "webcam"
    if is_webcam:
        if operator is None:
            raise HTTPException(409, "only the operator can turn on the webcam")
        try:
            await asyncio.to_thread(webcam.start)
        except OSError as error:
            raise HTTPException(503, str(error)) from error
    try:
        sdp = await webrtc.answer(offer.sdp, feeds[offer.camera], webcam.stop if is_webcam else None)
    except ValueError as error:
        raise HTTPException(400, str(error)) from error
    return {"type": "answer", "sdp": sdp}


@app.post("/scene/reset", dependencies=[OwnPageOnly])
def reset_scene():
    loop.reset_scene()
    return {"ok": True}


@app.get("/metrics")
def metrics():
    def summary(values):
        v = sorted(values)
        return {"count": len(v), **{f"p{p}": round(v[int(p / 100 * (len(v) - 1))], 1) for p in (50, 95, 99, 100) if v}}

    return {
        "safe_stop_ms": summary(loop.stops_ms.copy()),
        "cycle_ms": summary(loop.cycle_ms.copy()),
        "dropped": loop.controller.dropped,
        "webcam_on": webcam.on,
        "state": loop.state,
    }


def jpeg(frame) -> bytes:
    out = io.BytesIO()
    Image.fromarray(frame[:HEIGHT]).save(out, "JPEG", quality=80)
    return out.getvalue()


@app.get("/mjpeg/{camera}")
async def mjpeg(camera: Literal["overhead", "wrist"]):
    """Plain pictures, for when WebRTC cannot connect. Not offered for the webcam."""

    async def stream():
        with feeds[camera].watch() as feed:
            while True:
                await feed.pulse.wait()
                data = await asyncio.to_thread(jpeg, feed.frame)
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n"

    return StreamingResponse(stream(), media_type="multipart/x-mixed-replace; boundary=frame")


app.mount("/", StaticFiles(directory=Path(__file__).parent.parent / "web", html=True))

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 to allow other devices on your network")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    uvicorn.run(app, host=args.host, port=args.port, ws_max_size=4096, timeout_graceful_shutdown=1, access_log=False)
