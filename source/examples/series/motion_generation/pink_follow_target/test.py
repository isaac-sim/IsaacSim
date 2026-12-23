# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate follow-target control and headless rendering."""

from __future__ import annotations

import dataclasses
import faulthandler
from collections.abc import Iterator
from typing import Any
from unittest.mock import patch

import main as example
import numpy as np

_POSITION_TOLERANCE = 0.03


class RecordingViewer:
    """Forward to the example's viewer and copy each new render when the example checks ``alive``.

    Args:
        viewer: Real viewer used by the example.
        viewport: Context viewport supplying its frames.
        frames: Destination for ``(width, height, input_ordinal, pixels)`` tuples.
        keep_all: Keep every copied frame instead of only the first and the latest.
    """

    def __init__(
        self, viewer: Any, viewport: Any, frames: list[tuple[int, int, int, bytes]], keep_all: bool = False
    ) -> None:
        self.viewer, self.viewport, self.frames, self.keep_all, self.capture = viewer, viewport, frames, keep_all, 0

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
            if not self.keep_all and len(self.frames) > 2:
                del self.frames[1]
        return self.viewer.alive


def check_interactive_target(*, ready_after_frames: int = 0) -> None:
    """Check startup alignment and moving-target tracking with an in-process display stand-in.

    Args:
        ready_after_frames: Number of rendered frames to wait before reporting display readiness.

    Raises:
        AssertionError: Tracking starts before display readiness, misses the target, or the marker does not move.
    """
    marker_positions = []
    display_ready = False
    real_author_stage = example._author_stage
    real_run = example._run
    real_command = example._command_robot
    robot_config = example.load_pink_supported_robot("franka")
    tracking_errors = []

    def author_tracking_stage(context: Any) -> None:
        real_author_stage(context)
        # Readiness and tracking need real frames; keep their pixel work bounded under coverage.
        # The fixed-target check in main validates the example's full-resolution output.
        example.CameraSensor(context, example.CAMERA_PATH).get_render_products().set_resolutions([320, 180])

    class InteractiveViewer(example.Viewer):
        def __init__(self, viewport: Any, config: Any, **kwargs: Any) -> None:
            super().__init__(viewport, dataclasses.replace(config, desktop=False), **kwargs)
            self.source = viewport

        @property
        def ready(self) -> bool:
            nonlocal display_ready
            display_ready = self.source.read_capture_id() > ready_after_frames
            return display_ready

        @property
        def alive(self) -> bool:
            return super().alive and len(tracking_errors) < example.STEP_COUNT

    def observed_command(robot: Any, controller: Any, setpoint: Any, simulation_time: float) -> None:
        if not display_ready:
            raise AssertionError("Target tracking started before the display received its initial frame")
        if ready_after_frames and not tracking_errors:
            # While control waited, physics held the arm with the gravity compensation the example wrote after time
            # zero, which physics applied before its first integrating step.
            efforts = robot.get_dof_efforts().numpy()
            compensation = robot.get_dof_gravity_compensation_forces().numpy()
            if not np.allclose(efforts, compensation, rtol=1e-2, atol=1e-2) or not np.abs(compensation).max() > 1.0:
                raise AssertionError(f"Physics held the arm with efforts {efforts}, expected {compensation}")
        positions = dict(zip(robot.dof_names, robot.get_dof_positions().numpy()[0], strict=True))
        q = robot_config.q0.copy()
        for name in robot_config.controlled_joint_names:
            joint = robot_config.model.joints[robot_config.model.getJointId(name)]
            q[joint.idx_q] = positions[name]
        example.pin.framesForwardKinematics(robot_config.model, robot_config.data, q)
        pose = robot_config.data.oMf[robot_config.model.getFrameId(example.TOOL_FRAME)]
        fingertip = pose.translation + pose.rotation @ example.HAND_TO_FINGERTIP
        tracking_errors.append(float(np.linalg.norm(fingertip - example._compute_moving_target(simulation_time))))
        real_command(robot, controller, setpoint, simulation_time)

    def observed_run(context: Any, view: Any, *, visible: bool) -> Iterator[None]:
        program = real_run(context, view, visible=visible)
        try:
            for value in program:
                yield value
                matrix = view.read(example.TARGET_PATH, "omni:xform").numpy().reshape(4, 4)
                marker_positions.append(matrix[3, :3].copy())
        finally:
            program.close()

    with (
        patch.object(example, "_author_stage", author_tracking_stage),
        patch.object(example, "Viewer", InteractiveViewer),
        patch.object(example, "_run", observed_run),
        patch.object(example, "_command_robot", observed_command),
    ):
        example.main(visible=True)
    if len(marker_positions) < 6 or np.allclose(marker_positions[0], marker_positions[-1]):
        raise AssertionError("The interactive target marker did not move through scheduled writes")
    if len(tracking_errors) != example.STEP_COUNT or not np.isfinite(tracking_errors).all():
        raise AssertionError("The interactive tracking run did not complete with finite errors")
    if tracking_errors[0] > 0.001:
        raise AssertionError(f"Franka starts {tracking_errors[0]:.3f} m from its first target")
    if max(tracking_errors) > _POSITION_TOLERANCE:
        raise AssertionError(f"Moving-target tracking error reaches {max(tracking_errors):.3f} m")


def main() -> None:
    """Run the example headlessly and validate its observable behavior.

    Raises:
        RuntimeError: The robot misses the target, or rendered frames are missing, change layout, or do not advance.
    """
    frames: list[tuple[int, int, int, bytes]] = []
    target_errors: list[float] = []
    real_viewer = example.Viewer
    real_report_result = example._report_result

    def observed_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    def observed_report_result(*args: Any, **kwargs: Any) -> float:
        error = real_report_result(*args, **kwargs)
        target_errors.append(error)
        return error

    print("Pink test: fixed-target tracking and rendered frames", flush=True)
    with (
        patch.object(example, "Viewer", observed_viewer),
        patch.object(example, "_report_result", observed_report_result),
    ):
        example.main(visible=False)

    if len(target_errors) != 1 or not np.isfinite(target_errors[0]) or target_errors[0] > _POSITION_TOLERANCE:
        error = target_errors[0] if target_errors else float("inf")
        raise RuntimeError(
            f"Franka missed the Pink target by {error:.3f} m; " f"expected at most {_POSITION_TOLERANCE:.3f} m."
        )
    if len(frames) < 2:
        raise RuntimeError("OpenGL did not render both ends of the Pink operation.")
    initial_width, initial_height, initial_ordinal, _ = frames[0]
    final_width, final_height, final_ordinal, _ = frames[-1]
    if (final_width, final_height) != (initial_width, initial_height):
        raise RuntimeError("OpenGL changed the output layout during the Pink operation.")
    # The arm starts at a fixed target, so correct renders can contain identical pixels.
    if final_ordinal <= initial_ordinal:
        raise RuntimeError("OpenGL did not advance the rendered input ordinal.")
    print("Pink test: immediate display readiness and moving-target tracking", flush=True)
    check_interactive_target()
    # Keep physics holding the initial pose through a delayed desktop startup.
    print("Pink test: delayed display readiness and moving-target tracking", flush=True)
    check_interactive_target(ready_after_frames=300)
    print("Headless Pink rendering test passed.", flush=True)


if __name__ == "__main__":
    # Diagnose a stall in main() before the runner's 300-second timeout; keep in sync with timeout_seconds in
    # isaacsim.toml. Dump only once the test is about to be killed: the dump reads running threads' frames without
    # the GIL and can crash the process.
    faulthandler.dump_traceback_later(300 - 30)
    try:
        main()
    finally:
        faulthandler.cancel_dump_traceback_later()
