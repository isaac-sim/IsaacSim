# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Select a custom panel from renderer/index.js next to this program and lay it out beside the viewport."""

# doc-snippet: requires=display

import time

import numpy as np
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CallbackSource, Viewport, ViewportFrame

drawn = ViewportFrame(pixels=np.zeros((4, 4, 4), np.uint8), frame_id=1)
viewport = Viewport(CallbackSource(lambda: drawn), source_id="drawn")

# [start-custom-panel]
from pathlib import Path

viewer = Viewer(
    viewport,
    ViewerConfig(
        renderer=Path(__file__).parent / "renderer",
        panels=["viewports", "help"],
        layout={
            "type": "split",
            "direction": "horizontal",
            "children": [
                {"panel": "viewport:0", "size": 3},
                {"panel": "help", "size": 1},
            ],
        },
    ),
)
# [end-custom-panel]

served = viewer.router.resolve("GET", "/viewer/config").handler(None)
assert served["panels"] == ["viewports", "help"]
assert served["layout"]["children"][1] == {"panel": "help", "size": 1}
# The window draws only after renderer/index.js loads and registers its panels with startViewer.
viewer.start()
try:
    deadline = time.monotonic() + 120
    while not viewer.ready and time.monotonic() < deadline and viewer.control(interval=1 / 30):
        pass
    assert viewer.ready, "The window never drew; renderer/index.js did not start the viewer"
finally:
    viewer.close()
    viewport.close()
