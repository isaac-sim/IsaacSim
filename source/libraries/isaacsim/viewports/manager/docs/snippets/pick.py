# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Pick an object through a viewport whose connection supports point picks."""

import time
from typing import Any

from isaacsim.viewports.manager import ViewportManager, ViewportSource


class Markers:
    """Connection without images that reports one object in the left half of the view, up to the centre."""

    def describe(self) -> dict:
        """Describe a connection without images."""
        return {"type": "none"}

    def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        """Ignore demand; the connection draws nothing."""

    def picking_capabilities(self) -> dict[str, bool]:
        """Report support for point picks only."""
        return {"point": True, "region": False, "multiple_hits": False, "exact_capture": False}

    def pick(self, request: dict[str, Any]) -> dict[str, Any]:
        """Hit the marker when ``x`` is at most 0.5."""
        return {"hits": [{"object_id": "marker"}] if request["x"] <= 0.5 else []}

    def close(self) -> None:
        """Release nothing."""


manager = ViewportManager()
manager.register(ViewportSource("markers", "Markers", "example", Markers))
session = "session-1"
viewport_id = manager.open("markers", owner=session)["id"]
while manager.state(viewport_id, owner=session)["phase"] == "starting":
    time.sleep(0.01)
assert manager.picking_capabilities(viewport_id, owner=session)["point"]

# [start-pick]
result = manager.pick(viewport_id, owner=session, request={"x": 0.5, "y": 0.2, "maximum_hits": 1})
# [end-pick]

assert result == {"hits": [{"object_id": "marker"}]}
manager.stop()
assert manager.wait_stopped()
