# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Draw translation handles over a captured image and drag one to commit a scene property."""

# [start-overlay]
import numpy as np
from isaacsim.viewports.manager import ViewportManager
from isaacsim.viewports.visualizers import VisualizerManager

viewports = ViewportManager()
writes = []


def write_property(path: str, attribute: str, value: list[float], generation: int) -> dict:
    """Stand in for the scene owner, which applies the committed value to the stage."""
    writes.append((path, attribute, value))
    return {"applied": True}


from isaacsim.viewports.adapters import GizmoOverlay
from isaacsim.viewports.manager import ViewportFrame

visualizers = VisualizerManager(viewports, write_property=write_property)
overlay = GizmoOverlay(visualizers, "handles")
visualizers.register("handles", lambda: overlay, label="Handles", provider="overlay")
# A screen-space handle at the image center, bound to the cube's translation.
visualizers.put_object("handles", "cube", {"space": "screen", "value": [0.5, 0.5, 0.0]})
visualizers.bind_property("handles", "cube", path="/Cube", attribute="translation")

image = np.zeros((100, 100, 4), np.uint8)
drawn = overlay.compose(ViewportFrame(image, 1), image)  # A copy with the handle drawn; `image` is unchanged.
assert overlay.pointer("down", 0.5, 0.5)  # Within 12 pixels of the handle, so navigation ignores it.
overlay.pointer("move", 0.6, 0.6)  # A private preview; nothing is written yet.
overlay.pointer("up", 0.6, 0.6)  # Commits through write_property.

assert drawn.any() and not image.any()
assert writes == [("/Cube", "translation", [0.6, 0.6, 0.0])], writes
viewports.stop()
assert viewports.wait_stopped()
# The manager's callbacks reach this module's globals, which hold the manager; drop that reference to end the cycle.
del visualizers
# [end-overlay]
