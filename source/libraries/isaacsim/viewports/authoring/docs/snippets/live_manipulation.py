# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Hold an object's pose during a gesture through a pose backend, once per participant activation."""

# [start-live]
from dataclasses import dataclass

import numpy as np
from isaacsim.viewports.authoring import LiveManipulation


@dataclass
class View:
    """Stand-in for the activation's simulation view; LiveManipulation reads only its current_time."""

    current_time: int


class Poses:
    """Pose backend over a dictionary of object poses; a scene backend writes its simulation instead."""

    def __init__(self) -> None:
        self.poses = {"cube": (np.zeros((1, 3), np.float32), np.array([[0, 0, 0, 1]], np.float32))}

    def capture(self, path: str) -> tuple[np.ndarray, np.ndarray]:
        """Return the starting pose; extra tuple items would be passed back to restore."""
        return self.poses[path]

    def hold(self, path: str, position: np.ndarray, orientation: np.ndarray, view: View) -> None:
        """Hold a pose; the arrays are borrowed, so copy them to keep them."""
        self.poses[path] = position.copy(), orientation.copy()

    def restore(self, path: str, captured: tuple[np.ndarray, np.ndarray], view: View) -> None:
        """Restore the captured pose when the gesture is cancelled."""
        self.poses[path] = captured

    def flush(self, view: View) -> None:
        """Publish the poses held in this activation in one batch."""


backend = Poses()
live = LiveManipulation(backend)
# Call apply and tick in the participant activation, with its simulation view.
view = View(current_time=1_000_000)
command = {"action": "begin", "path": "cube", "gesture": "drag-1", "sequence": 0}
live.apply("client", command, view)
live.apply(
    "client", command | {"action": "update", "sequence": 1, "position": [0, 0, 2], "orientation": [0, 0, 0, 1]}, view
)
held = live.tick(view)["held"]
live.apply("client", command | {"action": "end", "sequence": 2}, view)
# [end-live]

assert held == ["cube"]
np.testing.assert_array_equal(backend.poses["cube"][0], [[0, 0, 2]])
assert live.tick(view)["held"] == []
