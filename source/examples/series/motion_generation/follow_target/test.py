# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate follow-target control and headless rendering."""

from __future__ import annotations

import dataclasses
from collections.abc import Iterator
from typing import Any
from unittest.mock import patch

import main as example
import numpy as np

_POSITION_TOLERANCE = 0.01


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


def check_interactive_target() -> None:
    """Run scheduled startup and moving-marker writes with an in-process display stand-in.

    Raises:
        AssertionError: The marker did not move through scheduled writes.
    """
    marker_positions = []
    display_ready = False
    real_run = example._run

    class InteractiveViewer(example.Viewer):
        def __init__(self, viewport: Any, config: Any, **kwargs: Any) -> None:
            super().__init__(viewport, dataclasses.replace(config, desktop=False), **kwargs)
            self.source = viewport

        @property
        def ready(self) -> bool:
            nonlocal display_ready
            display_ready = self.source.read_capture_id() > 0
            return display_ready

        @property
        def alive(self) -> bool:
            return super().alive and len(marker_positions) < 6

    def observed_run(context: Any, view: Any, *, visible: bool) -> Iterator[None]:
        if not display_ready:
            raise AssertionError("Control started before the display received its initial frame")
        program = real_run(context, view, visible=visible)
        try:
            for value in program:
                yield value
                matrix = view.read(example.TARGET_PATH, "omni:xform").numpy().reshape(4, 4)
                marker_positions.append(matrix[3, :3].copy())
        finally:
            program.close()

    with patch.object(example, "Viewer", InteractiveViewer), patch.object(example, "_run", observed_run):
        example.main(visible=True)
    if len(marker_positions) < 6 or np.allclose(marker_positions[0], marker_positions[-1]):
        raise AssertionError("The interactive target marker did not move through scheduled writes")


def main() -> None:
    """Run the example headlessly and validate its observable behavior.

    Raises:
        RuntimeError: The robot misses the target, or the rendered frames are missing, change layout, or do not show
            transform updates.
    """
    frames: list[tuple[int, int, int, bytes]] = []
    target_errors: list[float] = []
    real_viewer = example.Viewer
    real_report_result = example._report_result

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    def observed_report_result(*args: Any, **kwargs: Any) -> float:
        error = real_report_result(*args, **kwargs)
        target_errors.append(error)
        return error

    with (
        patch.object(example, "Viewer", recording_viewer),
        patch.object(example, "_report_result", observed_report_result),
    ):
        example.main(visible=False)

    if len(target_errors) != 1 or target_errors[0] > _POSITION_TOLERANCE:
        error = target_errors[0] if target_errors else float("inf")
        raise RuntimeError(
            f"Franka missed the RMPflow target by {error:.3f} m; expected at most {_POSITION_TOLERANCE:.3f} m."
        )
    if len(frames) < 2:
        raise RuntimeError("OpenGL did not render both ends of the RMPflow operation.")
    initial_width, initial_height, initial_ordinal, initial_rgba = frames[0]
    final_width, final_height, final_ordinal, final_rgba = frames[-1]
    if (final_width, final_height) != (initial_width, initial_height):
        raise RuntimeError("OpenGL changed the output layout during the RMPflow operation.")
    if final_ordinal <= initial_ordinal or final_rgba == initial_rgba:
        raise RuntimeError("OpenGL did not render the RMPflow transform updates.")
    check_interactive_target()
    print("Headless RMPflow rendering test passed.")


if __name__ == "__main__":
    main()
