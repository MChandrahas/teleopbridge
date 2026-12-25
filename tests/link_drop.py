"""Safety test against the real server: cut the operator link mid-motion and time the stop.

Run from the project folder: python -m tests.link_drop
20 drops kill the operator program; 5 more leave the link open but silent. Takes about 40 s.
"""

import asyncio
import json
import random
import subprocess
import sys
import threading
import time

import httpx
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from websockets.sync.client import connect

PORT = 8123
LIMIT_MS = 200
KILLS, STALLS = 20, 5


def command(seq, deadman, vy=0.0):
    return json.dumps({"v": 1, "type": "cmd", "session": "drop", "seq": seq, "t_client_ms": time.time() * 1000,
                       "deadman": deadman, "vel": {"x": 0.0, "y": vy, "z": 0.0, "yaw": 0.0}, "gripper": "hold"})


def drive(ws, seconds, deadman=True, vy=0.2, seq=0):
    for seq in range(seq, seq + round(seconds / 0.02)):
        ws.send(command(seq, deadman, vy))
        time.sleep(0.02)
    return seq + 1


def operator():
    """Child process: hold the deadman and sweep left and right until killed."""
    with connect(f"ws://127.0.0.1:{PORT}/ws") as ws:
        threading.Thread(target=lambda: [None for _ in ws], daemon=True).start()
        seq = drive(ws, 0.1, deadman=False)
        while True:
            for vy in (0.2, -0.2):
                seq = drive(ws, 0.8, vy=vy, seq=seq)


def metrics():
    return httpx.get(f"http://127.0.0.1:{PORT}/metrics").json()


def wait_for(check, what, timeout=10):
    end = time.time() + timeout
    while time.time() < end:
        try:
            m = metrics()
            if check(m):
                return m
        except (httpx.TransportError, KeyError):
            pass
        time.sleep(0.02)
    raise SystemExit(f"FAIL: timed out waiting for {what}")


def position():
    return metrics()["state"]["ee_pose"][:3]


def distance(a, b):
    return max(abs(p - q) for p, q in zip(a, b))


async def watch(camera):
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    pc.addTransceiver("video", direction="recvonly")
    tracks = asyncio.Queue()
    pc.on("track", tracks.put_nowait)
    await pc.setLocalDescription(await pc.createOffer())
    async with httpx.AsyncClient(timeout=30) as http:
        offer = {"camera": camera, "sdp": pc.localDescription.sdp}
        reply = (await http.post(f"http://127.0.0.1:{PORT}/webrtc/offer", json=offer)).json()
    await pc.setRemoteDescription(RTCSessionDescription(reply["sdp"], "answer"))
    track = await tracks.get()
    count, began = 0, time.perf_counter()
    while True:
        await track.recv()
        count += 1
        if count % 150 == 0:
            print(f"{camera} {count / (time.perf_counter() - began):.1f} fps", flush=True)


async def viewer():
    """Child process: watch both robot cameras, so stops are timed under a normal load."""
    await asyncio.gather(watch("overhead"), watch("wrist"))


def main():
    video = None
    server = subprocess.Popen([sys.executable, "-m", "server.app", "--port", str(PORT)], stderr=subprocess.DEVNULL)
    try:
        wait_for(lambda m: m["state"]["mode"], "the server")
        video = subprocess.Popen([sys.executable, "-m", "tests.link_drop", "viewer"], stdout=subprocess.PIPE, text=True)
        assert "fps" in video.stdout.readline(), "no video"
        rates = {}
        threading.Thread(target=lambda: [rates.update([line.split(" ", 1)]) for line in video.stdout], daemon=True).start()

        for n in range(1, KILLS + 1):
            child = subprocess.Popen([sys.executable, "-m", "tests.link_drop", "operator"])
            wait_for(lambda m: m["state"]["mode"] == "ACTIVE", "motion")
            time.sleep(random.uniform(0.2, 0.7))
            child.kill()
            child.wait()
            wait_for(lambda m: m["safe_stop_ms"]["count"] == n, f"stop {n}")
        killed = metrics()["safe_stop_ms"]

        for n in range(KILLS + 1, KILLS + STALLS + 1):
            with connect(f"ws://127.0.0.1:{PORT}/ws") as ws:
                threading.Thread(target=lambda ws=ws: [None for _ in ws], daemon=True).start()
                seq = drive(ws, 0.1, deadman=False)
                seq = drive(ws, random.uniform(0.3, 0.7), vy=random.choice((0.2, -0.2)), seq=seq)
                wait_for(lambda m: m["safe_stop_ms"]["count"] == n, f"stop {n}")
                rest = position()
                seq = drive(ws, 0.3, seq=seq)  # the link is back with the deadman still held
                assert distance(rest, position()) < 0.001, "moved without a fresh deadman press"
        result = metrics()

        with connect(f"ws://127.0.0.1:{PORT}/ws") as ws:
            threading.Thread(target=lambda: [None for _ in ws], daemon=True).start()
            seq = drive(ws, 0.1, deadman=False)
            seq = drive(ws, 0.4, seq=seq)
            ws.send(json.dumps({"v": 1, "type": "event", "name": "estop", "t_ms": 0}))
            seq = drive(ws, 0.1, seq=seq)
            rest = position()
            seq = drive(ws, 0.2, deadman=False, seq=seq)
            drive(ws, 0.5, seq=seq)
            assert metrics()["state"]["mode"] == "ESTOP" and distance(rest, position()) < 0.001, "moved during e-stop"
    finally:
        if video:
            video.kill()
        server.terminate()
        server.wait(timeout=10)

    print(f"{KILLS} killed links, last command to arm still (ms):", killed)
    print(f"with {STALLS} silent links added:", result["safe_stop_ms"])
    print("control cycle (ms), target 20:", result["cycle_ms"])
    print("video during the test:", {camera: rate.strip() for camera, rate in rates.items()})
    print("arm stayed still after e-stop and after reconnecting with the deadman held")
    worst = result["safe_stop_ms"]["p100"]
    print("PASS" if worst <= LIMIT_MS else "FAIL", f"- worst stop {worst} ms, limit {LIMIT_MS} ms")
    sys.exit(worst > LIMIT_MS)


if __name__ == "__main__":
    if sys.argv[1:] == ["operator"]:
        operator()
    elif sys.argv[1:] == ["viewer"]:
        asyncio.run(viewer())
    else:
        main()
