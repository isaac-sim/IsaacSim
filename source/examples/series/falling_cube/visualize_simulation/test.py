# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Validate the falling-cube simulation and its headless rendering."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example


class RecordingViewer:
    """Forward to the example's viewer and copy each new render when the example checks ``alive``.

    Args:
        viewer: Real viewer used by the example.
        viewport: Context viewport supplying its frames.
        frames: Destination for ``(width, height, input_ordinal, pixels)`` tuples.
    """

    def __init__(self, viewer: Any, viewport: Any, frames: list[tuple[int, int, int, bytes]]) -> None:
        self.viewer, self.viewport, self.frames, self.capture = (viewer, viewport, frames, 0)

    def __getattr__(self, name: str) -> Any:
        """Forward other attributes to the viewer."""
        return getattr(self.viewer, name)

    def __enter__(self) -> RecordingViewer:
        """Start the viewer."""
        self.viewer.start()
        return self

    def __exit__(self, *args: Any) -> None:
        """Close the viewer."""
        self.viewer.__exit__(*args)

    @property
    def alive(self) -> bool:
        """Copy a newly completed render, then report window liveness."""
        if self.viewport.read_capture_id() > self.capture:
            self.capture = self.viewport.read_capture_id()
            frame = self.viewer.read_frame()
            pixels = frame.read_pixels()
            self.frames.append((pixels.shape[1], pixels.shape[0], frame.input_ordinal, pixels.tobytes()))
            if len(self.frames) > 2:
                del self.frames[1]
        return self.viewer.alive


class _ObservedRigidBody:
    """Record cube heights while forwarding to a real rigid body.

    Args:
        rigid_body: Real rigid body receiving forwarded calls.
        heights: Destination for observed cube heights.
    """

    def __init__(self, rigid_body: Any, heights: list[float]) -> None:
        self._rigid_body = rigid_body
        self._heights = heights

    def __getattr__(self, name: str) -> Any:
        return getattr(self._rigid_body, name)

    def get_world_poses(self, *args: Any, **kwargs: Any) -> Any:
        poses = self._rigid_body.get_world_poses(*args, **kwargs)
        self._heights.append(float(poses[0].numpy()[0, 2]))
        return poses


def main() -> None:
    """Run the example headlessly and validate its observable behavior.

    Raises:
        RuntimeError: The cube does not fall, the rendered transforms do not update, or the one-step run reports
            before physics advances.
    """
    frames: list[tuple[int, int, int, bytes]] = []
    heights: list[float] = []
    real_viewer = example.Viewer
    real_rigid_body = example.RigidBody

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    class ObservedRigidBody:
        """Observe constructed rigid bodies while keeping the USD authoring API."""

        apply = staticmethod(real_rigid_body.apply)

        def __new__(cls, *args: Any, **kwargs: Any) -> _ObservedRigidBody:
            return _ObservedRigidBody(real_rigid_body(*args, **kwargs), heights)

    with patch.object(example, "Viewer", recording_viewer), patch.object(example, "RigidBody", ObservedRigidBody):
        example.main(visible=False)

    if len(heights) < 2 or heights[-1] >= heights[0]:
        raise RuntimeError("The simulated cube did not fall.")
    if len(frames) < 2 or frames[-1][2] <= frames[0][2] or frames[-1][3] == frames[0][3]:
        raise RuntimeError("OpenGL did not render the falling cube's OVStage transform updates.")
    # A one-step run must integrate once, rather than count the time-zero publication.
    heights.clear()
    with patch.object(example, "_SIMULATION_STEPS", 1), patch.object(example, "RigidBody", ObservedRigidBody):
        example.main(visible=False)
    if len(heights) != 2 or heights[-1] >= heights[0]:
        raise RuntimeError("The one-step run reported before physics advanced.")
    print("Headless rendering smoke test passed.")


if __name__ == "__main__":
    main()
