"""Sends one camera feed to one page over WebRTC."""

from fractions import Fraction

import aiortc.codecs.h264
import aiortc.codecs.vpx
from aiortc import MediaStreamTrack, RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from av import VideoFrame

from video.feeds import Feed

# aiortc starts at 0.5 Mbit/s, which smears moving pictures. On a local network 2 is nothing.
for codec in (aiortc.codecs.vpx, aiortc.codecs.h264):
    codec.DEFAULT_BITRATE, codec.MAX_BITRATE = 2_000_000, 4_000_000

connections: set[RTCPeerConnection] = set()


class FeedTrack(MediaStreamTrack):
    kind = "video"

    def __init__(self, feed: Feed, on_last_viewer=None):
        super().__init__()
        self._feed, self._on_last_viewer = feed, on_last_viewer
        feed.viewers += 1

    async def recv(self) -> VideoFrame:
        await self._feed.pulse.wait()
        frame = VideoFrame.from_ndarray(self._feed.frame, format="rgb24")
        frame.pts, frame.time_base = int(self._feed.t_ms * 90), Fraction(1, 90_000)
        return frame

    def stop(self):
        if self.readyState == "live":
            self._feed.viewers -= 1
            if not self._feed.viewers and self._on_last_viewer:
                self._on_last_viewer()
        super().stop()


async def answer(sdp: str, feed: Feed, on_last_viewer=None) -> str:
    """Accept a page's offer. Raises ValueError if the offer makes no sense."""
    # No ICE servers: the default would contact Google's, and a local network does not need one.
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    track = FeedTrack(feed, on_last_viewer)
    connections.add(pc)

    async def close():
        track.stop()
        connections.discard(pc)
        await pc.close()

    @pc.on("connectionstatechange")
    async def changed():
        if pc.connectionState in ("failed", "closed"):
            await close()

    try:
        await pc.setRemoteDescription(RTCSessionDescription(sdp, "offer"))
        pc.addTrack(track)
        await pc.setLocalDescription(await pc.createAnswer())
    except Exception as error:  # aiortc raises many kinds for a bad offer
        await close()
        raise ValueError("bad offer") from error
    return pc.localDescription.sdp


async def close_all():
    for pc in list(connections):
        await pc.close()
