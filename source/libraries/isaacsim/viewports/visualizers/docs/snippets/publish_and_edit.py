# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Publish debug objects to a visualizer backend, edit them as one client, and write bound edits to a scene."""

from __future__ import annotations

import time

# [start-publish]
from typing import Any

from isaacsim.viewports.manager import ViewportManager
from isaacsim.viewports.visualizers import VisualizerManager


class PrintingBackend:
    """Visualizer backend that prints each complete scene instead of drawing it."""

    def describe(self) -> dict[str, Any]:
        """Describe the presentation that clients embed."""
        return {"type": "embedded"}

    def replace_scene(self, objects: dict[str, dict[str, Any]]) -> None:
        """Draw the complete scene, keyed by object identifier."""
        print(objects)

    def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        """Resize or hide the viewer."""

    def close(self) -> None:
        """Release the viewer."""


viewports = ViewportManager()
visualizers = VisualizerManager(viewports)
source_id = visualizers.register("debug", PrintingBackend, label="Debug viewer", provider="printing")
print(source_id)  # visualizer:debug

visualizers.put_object("debug", "marker", {"value": [0.0, 0.0, 1.0], "space": "world"})
print(visualizers.snapshot("debug")["objects"]["marker"])
# [end-publish]

assert source_id == "visualizer:debug"
assert visualizers.snapshot("debug")["objects"]["marker"] == {"value": [0.0, 0.0, 1.0], "space": "world"}
# Opening a viewport creates the backend, which receives the current scene before the viewport is ready.
viewport = viewports.open(source_id, owner="client-1")["id"]
deadline = time.monotonic() + 5
while viewports.state(viewport, owner="client-1")["phase"] == "starting" and time.monotonic() < deadline:
    time.sleep(0.01)
assert viewports.state(viewport, owner="client-1")["phase"] == "ready"

# [start-edit]
edit = visualizers.begin_edit("debug", "marker", owner="client-1")
visualizers.update_edit("debug", edit, [0.0, 0.5, 1.0], owner="client-1")
print(visualizers.previews("debug", owner="client-1"))
receipt = visualizers.commit_edit("debug", edit, owner="client-1")
print(receipt)  # {'applied': True, 'target': 'debug'}
# [end-edit]

assert receipt == {"applied": True, "target": "debug"}
assert visualizers.snapshot("debug")["objects"]["marker"]["value"] == [0.0, 0.5, 1.0]
assert not visualizers.previews("debug", owner="client-1"), "A commit consumes its preview"


# [start-bind]
class Scene:
    """Stand-in for the application's authoritative scene."""

    #: Current scene generation; a bound edit applies only while its generation is current.
    generation: int = 1

    def write_property(self, path: str, attribute: str, value: Any, generation: int) -> dict[str, Any]:
        """Apply the value only while the generation in which the edit began is current."""
        if generation != self.generation:
            return {"applied": False}
        print(f"{path}.{attribute} = {value}")
        return {"applied": True}


scene = Scene()
scene_visualizers = VisualizerManager(
    viewports, generation=lambda: scene.generation, write_property=scene.write_property
)
scene_visualizers.register("scene", PrintingBackend, label="Scene viewer", provider="printing")
scene_visualizers.put_object("scene", "marker", {"value": [0.0, 0.0, 1.0], "space": "world"})
scene_visualizers.bind_property("scene", "marker", path="/World/Marker", attribute="xformOp:translate")
# [end-bind]

edit = scene_visualizers.begin_edit("scene", "marker", owner="client-1")
scene_visualizers.update_edit("scene", edit, [0.0, 0.5, 1.0], owner="client-1")
# The writer's receipt, not the manager's default {"applied": True, "target": "debug"}, proves it ran.
assert scene_visualizers.commit_edit("scene", edit, owner="client-1") == {"applied": True}
assert scene_visualizers.snapshot("scene")["objects"]["marker"]["value"] == [0.0, 0.5, 1.0]

scene.generation = 2
try:
    scene_visualizers.begin_edit("scene", "marker", owner="client-1")
except ValueError as error:
    assert "rebind" in str(error)
else:
    raise AssertionError("A bound object accepted an edit after the scene generation changed")
viewports.stop()
assert viewports.wait_stopped()
