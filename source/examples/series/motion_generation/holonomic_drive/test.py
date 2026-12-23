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

"""Validate holonomic-drive control and headless rendering."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example
import numpy as np

_MINIMUM_DISTANCE = 0.05
_WHEEL_VELOCITY_TOLERANCE = 0.35


class RecordingViewer:
    """Forward to the example's viewer and copy each new render when the example checks ``alive``.

    Args:
        viewer: Real viewer used by the example.
        viewport: Context viewport supplying its frames.
        frames: Destination for ``(width, height, input_ordinal, pixels)`` tuples.
    """

    def __init__(self, viewer: Any, viewport: Any, frames: list[tuple[int, int, int, bytes]]) -> None:
        self.viewer = viewer
        self.viewport = viewport
        self.frames = frames
        self.capture = 0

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


def main() -> None:
    """Run the example headlessly and validate its observable behavior.

    Raises:
        RuntimeError: The example does not report exactly one result, the wheel velocities do not track the targets,
            the robot does not move, or the rendered transforms do not update.
    """
    frames: list[tuple[int, int, int, bytes]] = []
    results: list[tuple[np.ndarray, np.ndarray, float]] = []
    real_viewer = example.Viewer
    real_report_result = example._report_result

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    def observed_report_result(
        robot: Any, initial_position: np.ndarray, wheel_indices: np.ndarray, commanded_wheel_velocities: np.ndarray
    ) -> tuple[np.ndarray, float]:
        measured_wheel_velocities, distance = real_report_result(
            robot, initial_position, wheel_indices, commanded_wheel_velocities
        )
        results.append((measured_wheel_velocities, commanded_wheel_velocities, distance))
        return measured_wheel_velocities, distance

    with (
        patch.object(example, "Viewer", recording_viewer),
        patch.object(example, "_report_result", observed_report_result),
    ):
        example.main(visible=False)

    if len(results) != 1:
        raise RuntimeError("The holonomic-drive example did not report exactly one result.")
    measured_wheel_velocities, commanded_wheel_velocities, distance = results[0]
    if not np.allclose(measured_wheel_velocities, commanded_wheel_velocities, atol=_WHEEL_VELOCITY_TOLERANCE):
        raise RuntimeError("Kaya's measured wheel velocities did not track the holonomic-drive controller targets.")
    if distance < _MINIMUM_DISTANCE:
        raise RuntimeError("The holonomic-drive robot did not move.")
    if len(frames) < 2 or frames[-1][2] <= frames[0][2] or frames[-1][3] == frames[0][3]:
        raise RuntimeError("OpenGL did not render the holonomic-drive transform updates.")
    print("Holonomic drive example passed.")
    print("Headless holonomic-drive rendering test passed.")


if __name__ == "__main__":
    main()
