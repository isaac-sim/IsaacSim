# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Answer a browser's WebRTC offer with a video session that streams a managed viewport."""

import time

import aiortc
import numpy as np
from isaacsim.viewports.manager import ViewportFrame, ViewportSource


class Red:
    """Connection that returns one red image."""

    def __init__(self) -> None:
        pixels = np.zeros((96, 128, 4), np.uint8)
        pixels[..., (0, 3)] = 255
        self.frame = ViewportFrame(pixels=pixels, frame_id=1)

    def describe(self) -> dict:
        """Describe an image connection."""
        return {"type": "image"}

    def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        """Ignore demand; the image never changes."""

    def read_frame(self) -> ViewportFrame | None:
        """Return the red image."""
        return self.frame

    def close(self) -> None:
        """Release nothing."""


# [start-webrtc]
import asyncio

from isaacsim.viewports.manager import ViewportManager
from isaacsim.viewports.video import WebRtcSession


async def answer_offer(
    manager: ViewportManager, viewport_id: str, owner: str, offer_sdp: str
) -> tuple[WebRtcSession, str]:
    """Answer a browser's offer with a session that streams the viewport; return the session and answer SDP."""
    session = WebRtcSession(
        lambda: manager.read_frame(viewport_id, owner=owner),
        max_fps=60,
    )
    # answer() blocks until local ICE gathering completes.
    answer = await asyncio.to_thread(session.answer, offer_sdp)
    # Keep the session while the browser watches; releasing it ends the stream.
    return session, answer


# [end-webrtc]


async def browser(manager: ViewportManager, viewport_id: str, owner: str) -> np.ndarray:
    """Stand in for a browser: offer to receive video, apply the answer and decode one frame."""
    peer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
    track = asyncio.get_running_loop().create_future()
    peer.on("track", track.set_result)
    peer.addTransceiver("video", direction="recvonly")
    await peer.setLocalDescription(await peer.createOffer())
    session, answer = await answer_offer(manager, viewport_id, owner, peer.localDescription.sdp)
    try:
        await peer.setRemoteDescription(aiortc.RTCSessionDescription(sdp=answer, type="answer"))
        received = await asyncio.wait_for((await asyncio.wait_for(track, 10)).recv(), 20)
        return received.to_ndarray(format="rgb24")
    finally:
        await peer.close()
        await asyncio.to_thread(session.close)


manager = ViewportManager()
manager.register(ViewportSource("red", "Red image", "example", Red))
pane = manager.open("red", owner="browser-1")["id"]
manager.update(pane, owner="browser-1", visible=True, width=128, height=96)
while manager.state(pane, owner="browser-1")["phase"] == "starting":
    time.sleep(0.01)
decoded = asyncio.run(browser(manager, pane, "browser-1"))
manager.close(pane, owner="browser-1")
manager.stop()
assert manager.wait_stopped()

assert decoded.shape == (96, 128, 3)
assert decoded[..., 0].mean() > 240 and decoded[..., 1:].mean() < 10, "The browser did not receive the red image"
