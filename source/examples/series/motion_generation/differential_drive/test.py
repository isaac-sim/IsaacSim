# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate differential-drive control and headless rendering."""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Any
from unittest.mock import patch

import main as example

_MINIMUM_DISTANCE = 0.05
_MAXIMUM_VERTICAL_DISPLACEMENT = 0.05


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
        RuntimeError: The example does not report exactly one result, the wheel targets are unexpected, the robot
            does not move, turn left, or stay on the ground, or the rendered transforms do not update.
    """
    frames: list[tuple[int, int, int, bytes]] = []
    results: list[SimpleNamespace] = []
    real_viewer = example.Viewer
    real_report_result = example._report_result

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    def observed_report_result(
        robot: Any, initial_position: Any, commanded_left: float, commanded_right: float
    ) -> float:
        distance = real_report_result(robot, initial_position, commanded_left, commanded_right)
        final_position = robot.get_world_poses()[0].numpy()[0]
        lateral_displacement = float(final_position[1] - initial_position[1])
        vertical_displacement = abs(float(final_position[2] - initial_position[2]))
        results.append(
            SimpleNamespace(
                distance=distance,
                lateral_displacement=lateral_displacement,
                vertical_displacement=vertical_displacement,
                commanded_left=commanded_left,
                commanded_right=commanded_right,
            )
        )
        return distance

    # Check displacement after half a turn; a full loop can end near the starting position.
    steps = round(math.pi / (example.YAW_RATE / example.RATE.hz))
    with (
        patch.object(example, "STEP_COUNT", steps),
        patch.object(example, "Viewer", recording_viewer),
        patch.object(example, "_report_result", observed_report_result),
    ):
        example.main(visible=False)

    if len(results) != 1:
        raise RuntimeError("The differential-drive example did not report exactly one result.")
    result = results[0]
    expected_left = (2.0 * example.LINEAR_SPEED - example.YAW_RATE * example.WHEEL_BASE) / (2.0 * example.WHEEL_RADIUS)
    expected_right = (2.0 * example.LINEAR_SPEED + example.YAW_RATE * example.WHEEL_BASE) / (2.0 * example.WHEEL_RADIUS)
    if not (
        math.isclose(result.commanded_left, expected_left, rel_tol=1e-5)
        and math.isclose(result.commanded_right, expected_right, rel_tol=1e-5)
    ):
        raise RuntimeError(
            f"Unexpected wheel speeds [{result.commanded_left}, {result.commanded_right}]; "
            f"expected [{expected_left:.3f}, {expected_right:.3f}]."
        )
    if result.distance < _MINIMUM_DISTANCE:
        raise RuntimeError("The differential-drive robot did not move.")
    # The DD100 starts facing +X, so a left turn moves it toward +Y.
    if result.lateral_displacement < _MINIMUM_DISTANCE:
        raise RuntimeError("The differential-drive robot did not turn left.")
    if result.vertical_displacement > _MAXIMUM_VERTICAL_DISPLACEMENT:
        raise RuntimeError("The differential-drive robot moved vertically instead of remaining on the ground.")
    if len(frames) < 2 or frames[-1][2] <= frames[0][2] or frames[-1][3] == frames[0][3]:
        raise RuntimeError("OpenGL did not render the differential-drive transform updates.")
    print("Differential drive example passed.")
    print("Headless differential-drive rendering test passed.")


if __name__ == "__main__":
    main()
