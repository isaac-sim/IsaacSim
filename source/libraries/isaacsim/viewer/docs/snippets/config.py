# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure a watch-only viewer and a viewer with stage and property panels, and check what clients receive."""

import dataclasses
import json
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlsplit

import numpy as np
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.context.local import make_local_context
from isaacsim.rendering.lite.gl import RENDERER_ID
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CallbackSource, CameraNavigation, RenderProductSource, Viewport, ViewportFrame


def call(viewer: Viewer, path: str, body: dict) -> tuple[int, dict]:
    """POST JSON to the viewer and return the status and decoded reply."""
    # viewer.url is the browser URL with the launch token; requests go to its origin.
    request = urllib.request.Request(viewer.url.split("/?")[0] + path, data=json.dumps(body).encode(), method="POST")
    request.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(request, timeout=10) as reply:
            return reply.status, json.loads(reply.read())
    except HTTPError as error:
        with error:
            return error.code, {}


def camera_request(viewer: Viewer, session: str, pane: str, operations: dict) -> int:
    """Send camera operations; the request completes when viewer control runs on this thread."""
    with ThreadPoolExecutor() as pool:
        result = pool.submit(call, viewer, f"/managed-camera?session={session}", {"id": pane, "operations": operations})
        deadline = time.monotonic() + 10
        while not result.done():
            assert time.monotonic() < deadline, "The camera request did not complete"
            viewer.control()
            time.sleep(0.005)
        return result.result()[0]


context = make_local_context()
context.create()
CameraSensor.define(context, "/Viewer/Camera", provider=RENDERER_ID)
context.finalize()
clicks = []

# [start-watch]
config = ViewerConfig(title="My simulation", clicks=False, layout_editing=False)
# [end-watch]

with Viewport(
    RenderProductSource(context, "/Viewer/Camera/RenderProduct"),
    navigation=CameraNavigation(path="/Viewer/Camera", eye=(-4, 3, 2), target=(0, 0, 0)),
    on_click=lambda origin, direction: clicks.append(direction),
) as viewport:
    with Viewer(viewport, dataclasses.replace(config, desktop=False)) as viewer:
        served = viewer.router.resolve("GET", "/viewer/config").handler(None)
        # Camera requests need constructor rights, which the launch token in viewer.url gives.
        token = parse_qs(urlsplit(viewer.url).query)["token"][0]
        author = call(viewer, "/connect", {"role": "constructor", "token": token})[1]["session_id"]
        pane = call(viewer, f"/managed-viewports/open?session={author}", {"source": viewport.source_id})[1]["id"]
        assert camera_request(viewer, author, pane, {"click": [0.5, 0.5]}) == 403, "A click was accepted"
        assert camera_request(viewer, author, pane, {"orbit": [20, 0]}) == 200, "Navigation was refused"
assert not clicks
assert served["layoutEditing"] is False

# [start-stage]
config = ViewerConfig(title="My simulation", panels=["viewports", "stage", "property"])
# [end-stage]

with Viewport(RenderProductSource(context, "/Viewer/Camera/RenderProduct")) as viewport:
    viewer = Viewer(viewport, dataclasses.replace(config, desktop=False))
    assert viewer.router.resolve("GET", "/viewer/config").handler(None)["panels"] == ["viewports", "stage", "property"]
    viewer.close()
drawn = ViewportFrame(pixels=np.zeros((4, 4, 4), np.uint8), frame_id=1)
with Viewport(CallbackSource(lambda: drawn), source_id="drawn") as drawn_viewport:
    try:
        Viewer(drawn_viewport, dataclasses.replace(config, desktop=False))
    except ValueError as error:
        assert "simulation data" in str(error)
    else:
        raise AssertionError("Stage panels were accepted without a viewport that reads simulation data")
context.close()
