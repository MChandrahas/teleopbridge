import asyncio
import time

import numpy as np
import pytest
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from fastapi.testclient import TestClient

from server.app import app
from video import webrtc
from video.feeds import HEIGHT, STRIP, WIDTH, Feed, Webcam, read_stamp, stamp

FAKE_CAMERA = ("lavfi", f"testsrc=size={WIDTH}x{HEIGHT}:rate=30,realtime")  # moving test picture, no real camera


def clock():
    return time.perf_counter() * 1000


@pytest.mark.parametrize("ms", [0, 1, 3000000123, 2**32 - 1, 2**32 * 416 + 7])
def test_stamp_round_trip(ms):
    image = np.full((HEIGHT, WIDTH, 3), 90, np.uint8)
    stamped = stamp(image, ms)
    assert stamped.shape == (HEIGHT + STRIP, WIDTH, 3) and (stamped[:HEIGHT] == image).all()
    assert read_stamp(stamped) == ms % 2**32


def test_damaged_stamp_is_refused():
    stamped = stamp(np.zeros((HEIGHT, WIDTH, 3), np.uint8), 123456)
    stamped[HEIGHT:, :16] = 255 - stamped[HEIGHT:, :16]
    assert read_stamp(stamped) is None


async def watch(feed, frames, on_last_viewer=None):
    """Be the page: connect, and return the delay of each frame in ms."""
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    pc.addTransceiver("video", direction="recvonly")
    tracks = asyncio.Queue()
    pc.on("track", tracks.put_nowait)
    await pc.setLocalDescription(await pc.createOffer())
    sdp = await webrtc.answer(pc.localDescription.sdp, feed, on_last_viewer)
    await pc.setRemoteDescription(RTCSessionDescription(sdp, "answer"))
    track = await tracks.get()
    delays = []
    for _ in range(frames):
        image = (await asyncio.wait_for(track.recv(), 10)).to_ndarray(format="rgb24")
        taken = read_stamp(image)
        delays.append(None if taken is None else clock() - taken)
    await pc.close()
    return delays


def test_webcam_streams_over_webrtc_and_switches_off_with_the_last_viewer():
    async def run():
        feed = Feed()
        feed.pulse.bind(asyncio.get_running_loop())
        webcam = Webcam(feed, clock, FAKE_CAMERA)
        await asyncio.to_thread(webcam.start)
        assert webcam.on
        delays = await watch(feed, 60, webcam.stop)
        for _ in range(100):
            if not webcam.on:
                break
            await asyncio.sleep(0.05)
        assert not webcam.on and feed.viewers == 0 and not webrtc.connections
        await asyncio.to_thread(webcam.start)  # and it can be turned on again
        assert webcam.on
        webcam.stop()
        return delays

    delays = asyncio.run(run())
    assert None not in delays  # the time stamp survives video compression
    assert sorted(delays)[len(delays) // 2] < 150


def test_missing_webcam_is_a_clear_error():
    webcam = Webcam(Feed(), clock, ("lavfi", "nosuchcamera"))
    with pytest.raises(OSError, match="could not open the webcam"):
        webcam.start()
    assert not webcam.on or not webcam._thread.join(1)


def test_bad_offers_are_refused_and_leave_nothing_behind():
    async def run():
        feed = Feed()
        with pytest.raises(ValueError):
            await webrtc.answer("not sdp", feed)
        assert feed.viewers == 0 and not webrtc.connections

    asyncio.run(run())


def test_other_websites_are_kept_out():
    client = TestClient(app)  # not started, so nothing here can touch the arm or a camera
    evil = {"Origin": "http://evil.example"}
    body = {"camera": "webcam", "sdp": "x"}
    assert client.post("/webrtc/offer", json=body, headers=evil).status_code == 403
    assert client.post("/scene/reset", headers=evil).status_code == 403
    with pytest.raises(Exception) as refused, client.websocket_connect("/ws", headers=evil):
        pass
    assert getattr(refused.value, "code", None) == 1008
    # The right website, but nobody is operating the arm.
    assert client.post("/webrtc/offer", json=body, headers={"Origin": "http://testserver"}).status_code == 409
    assert client.get("/mjpeg/webcam").status_code == 422
