# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Share one image source with a viewport, then read and release its frame."""

# [start-share]
import time

import numpy as np
from isaacsim.viewports.manager import ViewportFrame, ViewportManager, ViewportSource


class SolidColor:
    """Connection that returns one image; a real connection reads its producer."""

    def __init__(self) -> None:
        self.frame = ViewportFrame(pixels=np.full((480, 640, 4), 128, np.uint8), frame_id=1)

    def describe(self) -> dict:
        """Describe an image connection."""
        return {"type": "image"}

    def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        """Ignore demand; the image never changes."""

    def read_frame(self) -> ViewportFrame | None:
        """Return the gray image."""
        return self.frame

    def close(self) -> None:
        """Release nothing."""


manager = ViewportManager()
manager.register(ViewportSource("gray", "Gray image", "example", SolidColor))
pane = manager.open("gray", owner="session-1")
manager.update(pane["id"], owner="session-1", visible=True, width=640, height=480)
while manager.state(pane["id"], owner="session-1")["phase"] == "starting":
    time.sleep(0.01)
frame = manager.read_frame(pane["id"], owner="session-1")
manager.close(pane["id"], owner="session-1")
manager.stop()
if not manager.wait_stopped():
    raise RuntimeError("Viewport callbacks are still running; call wait_stopped again before releasing the sources")
# [end-share]

assert frame is not None and frame.frame_id == 1
assert frame.source == "gray"
assert frame.read_pixels().shape == (480, 640, 4)
