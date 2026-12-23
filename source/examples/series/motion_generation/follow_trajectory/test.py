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

"""Validate the repeating Franka trajectory and its headless rendering."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example
import numpy as np

_COMMAND_TOLERANCE = 1.0e-4
_MINIMUM_MEASURED_TRAVEL = 0.4
_RETURN_TOLERANCE = 0.015


class _Observations:
    """Test-specific observations collected from the example's articulation and viewport."""

    def __init__(self) -> None:
        self.dof_names: list[str] = []
        self.commanded_positions: list[np.ndarray] = []
        self.measured_positions: list[np.ndarray] = []
        self.frames: list[tuple[int, int, int, bytes]] = []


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
        return self.viewer.alive


class _ObservedArticulation:
    """Record Franka commands and measurements while forwarding to a real articulation.

    Args:
        articulation: Real articulation receiving forwarded calls.
        observations: Destination for observed state.
    """

    def __init__(self, articulation: Any, observations: _Observations) -> None:
        self._articulation = articulation
        self._observations = observations
        self._observations.dof_names = list(articulation.dof_names)
        self._targets_written = False

    def __getattr__(self, name: str) -> Any:
        return getattr(self._articulation, name)

    def set_dof_position_targets(self, values: Any, *args: Any, **kwargs: Any) -> Any:
        """Forward one position-target command; the next recording reads the targets physics applied.

        Args:
            values: Joint command or position values.
            *args: Additional positional arguments forwarded to the articulation.
            **kwargs: Additional keyword arguments forwarded to the articulation.

        Returns:
            Result of the forwarded articulation operation.
        """
        self._targets_written = True
        return self._articulation.set_dof_position_targets(values, *args, **kwargs)

    def record_dof_positions(self) -> None:
        """Record joint positions, and the position targets physics applied in the step since they were written."""
        if self._targets_written:
            targets = self._articulation.get_dof_position_targets().numpy()[0].copy()
            self._observations.commanded_positions.append(targets)
            self._targets_written = False
        positions = self._articulation.get_dof_positions()
        self._observations.measured_positions.append(positions.numpy()[0].copy())


def _validate_trajectory(observations: _Observations) -> tuple[float, float]:
    """Validate one commanded and measured round trip.

    Args:
        observations: State collected during the example run.

    Returns:
        Maximum measured travel from pose A and final return error.

    Raises:
        RuntimeError: No observations exist, both poses were not commanded, the robot moved too little, or it did
            not return to pose A.
    """
    if not observations.commanded_positions or not observations.measured_positions:
        raise RuntimeError("The Franka trajectory produced no articulation observations.")

    arm_indices = [observations.dof_names.index(name) for name in example._ARM_JOINTS]
    pose_a = np.asarray(example._POSE_A)
    pose_b = np.asarray(example._POSE_B)
    commanded = np.asarray(observations.commanded_positions)[:, arm_indices]
    measured = np.asarray(observations.measured_positions)[:, arm_indices]
    finger_indices = [observations.dof_names.index(name) for name in example._FINGER_JOINTS]
    finger_targets = np.asarray(observations.commanded_positions)[:, finger_indices]
    if not np.allclose(finger_targets, example._FINGER_POSITION, atol=_COMMAND_TOLERANCE):
        raise RuntimeError("The Franka trajectory changed the open-finger position targets.")

    pose_a_command_error = float(np.min(np.linalg.norm(commanded - pose_a, axis=1)))
    pose_b_command_error = float(np.min(np.linalg.norm(commanded - pose_b, axis=1)))
    if max(pose_a_command_error, pose_b_command_error) > _COMMAND_TOLERANCE:
        raise RuntimeError("The trajectory did not command both configured Franka poses.")

    maximum_travel = float(np.max(np.linalg.norm(measured - pose_a, axis=1)))
    if maximum_travel < _MINIMUM_MEASURED_TRAVEL:
        raise RuntimeError(f"The Franka moved only {maximum_travel:.3f} rad from pose A.")

    return_error = float(np.linalg.norm(measured[-1] - pose_a))
    if return_error > _RETURN_TOLERANCE:
        raise RuntimeError(f"The Franka ended {return_error:.3f} rad from pose A after one round trip.")
    return maximum_travel, return_error


def _validate_rendering(observations: _Observations) -> int:
    """Validate that OpenGL rendered visible motion during the round trip.

    Args:
        observations: State collected during the example run.

    Returns:
        Largest number of pixels changed from the initial frame.

    Raises:
        RuntimeError: Too few frames were rendered, the output layout changed, or too few pixels changed.
    """
    if len(observations.frames) < 3:
        raise RuntimeError("OpenGL did not render the start, opposite pose, and end of the Franka trajectory.")
    initial_width, initial_height, _, initial_rgba = observations.frames[0]
    initial_pixels = np.frombuffer(initial_rgba, dtype=np.uint8).reshape(-1, 4)
    changed_pixel_counts = []
    for width, height, _, rgba in observations.frames[1:]:
        if (width, height) != (initial_width, initial_height):
            raise RuntimeError("OpenGL changed the output layout during the Franka trajectory.")
        pixels = np.frombuffer(rgba, dtype=np.uint8).reshape(-1, 4)
        changed_pixel_counts.append(
            int(np.count_nonzero(np.any(np.abs(pixels.astype(np.int16) - initial_pixels.astype(np.int16)) > 4, axis=1)))
        )
    changed_pixels = max(changed_pixel_counts)
    minimum_changed_pixels = initial_width * initial_height // 200
    if changed_pixels < minimum_changed_pixels:
        raise RuntimeError(
            f"OpenGL changed only {changed_pixels} pixels during the Franka trajectory; "
            f"expected at least {minimum_changed_pixels}."
        )
    return changed_pixels


def main() -> None:
    """Run one trajectory cycle headlessly and validate its observable behavior."""
    observations = _Observations()
    real_viewer = example.Viewer
    real_articulation = example.Articulation
    observed_articulations: list[_ObservedArticulation] = []

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], observations.frames)

    def observed_articulation(*args: Any, **kwargs: Any) -> _ObservedArticulation:
        articulation = _ObservedArticulation(real_articulation(*args, **kwargs), observations)
        observed_articulations.append(articulation)
        return articulation

    def observe_step() -> None:
        for articulation in observed_articulations:
            articulation.record_dof_positions()

    real_run = example._run

    def observed_run(context: Any, *, visible: bool) -> Any:
        program = real_run(context, visible=visible)
        try:
            for value in program:
                yield value
                observe_step()
        finally:
            program.close()

    with (
        patch.object(example, "Viewer", recording_viewer),
        patch.object(example, "Articulation", observed_articulation),
        patch.object(example, "_run", observed_run),
    ):
        example.main(visible=False)

    maximum_travel, return_error = _validate_trajectory(observations)
    changed_pixels = _validate_rendering(observations)
    print(f"Franka trajectory completed: maximum travel {maximum_travel:.3f} rad, return error {return_error:.3f} rad.")
    print("Headless Franka trajectory rendering test passed.")
    print(f"Changed pixels: {changed_pixels}.")


if __name__ == "__main__":
    main()
