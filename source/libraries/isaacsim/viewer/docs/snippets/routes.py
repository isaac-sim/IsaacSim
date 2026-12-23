# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register application routes on a viewer and call them with observer and operator sessions."""

import json
import queue
import urllib.request
from urllib.error import HTTPError
from urllib.request import urlopen

import numpy as np
from isaacsim.application.host import Request
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CallbackSource, Viewport, ViewportFrame

actions = queue.Queue(maxsize=16)


def snapshot() -> dict:
    """Return a consistent copy of the application state."""
    return {"pending": actions.qsize()}


def queue_action(request: Request) -> dict:
    """Validate an action on the HTTP thread and queue it for the simulation loop."""
    actions.put_nowait(request.json()["action"])
    return {"queued": True}


def call(method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
    """Send a JSON request to the viewer and return the status and decoded reply."""
    data = None if body is None else json.dumps(body).encode()
    # viewer.url is the browser URL with the launch token; requests go to its origin.
    request = urllib.request.Request(viewer.url.split("/?")[0] + path, data=data, method=method)
    request.add_header("Content-Type", "application/json")
    try:
        with urlopen(request, timeout=10) as reply:
            return reply.status, json.loads(reply.read())
    except HTTPError as error:
        with error:
            return error.code, {}


drawn = ViewportFrame(pixels=np.zeros((4, 4, 4), np.uint8), frame_id=1)
viewport = Viewport(CallbackSource(lambda: drawn), source_id="drawn")
viewer = Viewer(viewport, ViewerConfig(desktop=False))

# [start-routes]
from isaacsim.application.host import Access

viewer.router.add("GET", "/example/state", lambda request: snapshot(), access=Access.SESSION)
viewer.router.add("POST", "/example/action", queue_action, access=Access.COMMAND)
# [end-routes]

with viewer:
    assert call("GET", "/example/state")[0] == 401, "A request without a session was accepted"
    observer = call("POST", "/connect", {"role": "observer"})[1]["session_id"]
    operator = call("POST", "/connect", {"role": "operator"})[1]["session_id"]
    assert call("GET", f"/example/state?session={observer}") == (200, {"pending": 0})
    assert call("POST", f"/example/action?session={observer}", {"action": "reset"})[0] == 403
    assert call("POST", f"/example/action?session={operator}", {"action": "reset"}) == (200, {"queued": True})
    assert actions.get_nowait() == "reset"
viewport.close()
