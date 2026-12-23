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

"""Validate that the viewer's process renders the cube that the physics process moves."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example
from isaacsim.context.local import LocalContext


class RecordingViewer:
    """Forward to the example's viewer and copy each new render when the example checks ``alive``.

    Args:
        viewer: Real viewer used by the example.
        viewport: Context viewport supplying its frames.
        frames: Destination for ``(input_ordinal, pixels)`` of the first and latest renders.
    """

    def __init__(self, viewer: Any, viewport: Any, frames: list[tuple[int, bytes]]) -> None:
        self.viewer, self.viewport, self.frames, self.capture = viewer, viewport, frames, 0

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
            self.frames.append((frame.input_ordinal, frame.read_pixels().tobytes()))
            if len(self.frames) > 2:
                del self.frames[1]
        return self.viewer.alive


def main() -> None:
    """Run both processes headlessly and validate the drop and its renders.

    Raises:
        RuntimeError: The cube does not fall, or the renders do not follow the physics process's transforms.
    """
    frames: list[tuple[int, bytes]] = []
    heights: list[float] = []
    real_viewer = example.Viewer
    real_height = example.cube_height

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    def recorded_height(context: LocalContext) -> float:
        heights.append(real_height(context))
        return heights[-1]

    with patch.object(example, "Viewer", recording_viewer), patch.object(example, "cube_height", recorded_height):
        example.main(visible=False)
    # The cube starts 2 m up and comes to rest on the ground, its center half its size above it.
    if len(heights) != 2 or heights[0] != 2.0 or abs(heights[1] - 0.5) > 0.05:
        raise RuntimeError(f"The cube did not fall as simulated: {heights}")
    if len(frames) < 2 or frames[-1][0] <= frames[0][0] or frames[-1][1] == frames[0][1]:
        raise RuntimeError("The viewer did not render the transforms of the physics process.")
    print("Remote physics viewer test passed.")


if __name__ == "__main__":
    main()
