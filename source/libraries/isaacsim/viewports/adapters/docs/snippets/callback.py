# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Show frames that an application callback returns, then read one through a viewport manager."""

import time

import numpy as np

pixels = np.zeros((480, 640, 4), np.uint8)
pixels[..., 1] = 200

# [start-callback]
from isaacsim.viewports.adapters import CallbackSource, Viewport
from isaacsim.viewports.manager import ViewportFrame

latest = {"frame": None}


def read() -> ViewportFrame | None:
    """Return the latest drawn frame, or None before the first one."""
    return latest["frame"]


# After drawing pixels, an (height, width, 4) uint8 RGBA array; frame ids start at one.
latest["frame"] = ViewportFrame(pixels=pixels, frame_id=1)
viewport = Viewport(CallbackSource(read), source_id="drawn", label="Drawn")
# [end-callback]

from isaacsim.viewports.manager import ViewportManager

manager = ViewportManager()
viewport.register(manager)
pane = manager.open("drawn", owner="client")["id"]
manager.update(pane, owner="client", visible=True, width=640, height=480)
deadline = time.monotonic() + 10
while (frame := manager.read_frame(pane, owner="client")) is None:
    assert time.monotonic() < deadline, "The callback viewport produced no frame"
    time.sleep(0.01)
assert frame.frame_id == 1
assert np.array_equal(frame.read_pixels(), pixels)
assert viewport.read_capture_id() == 1
manager.stop()
assert manager.wait_stopped()
viewport.close()
