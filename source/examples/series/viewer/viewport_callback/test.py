# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify that one viewer shows advancing OpenGL images and the newest image the application drew."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example


class RecordingCanvas(example.Canvas):
    """The example's canvas, recorded so the test knows when an image has been drawn."""

    instances: list[RecordingCanvas] = []

    def __init__(self) -> None:
        super().__init__()
        RecordingCanvas.instances.append(self)


class RecordingViewer:
    """Inspect each viewport's newest image while forwarding the example's viewer lifecycle.

    Args:
        viewer: Real viewer used by the example.
        viewports: Scene and canvas viewports given to the viewer, in order.
        captures: Destination for the frame ids each viewport showed, by label.
    """

    def __init__(self, viewer: Any, viewports: list[Any], captures: dict[str, list[int]]) -> None:
        self.viewer, (self.scene, self.drawn), self.captures = viewer, viewports, captures
        self.seen = 0

    def __getattr__(self, name: str) -> Any:
        """Forward other attributes to the viewer."""
        return getattr(self.viewer, name)

    def __enter__(self) -> RecordingViewer:
        """Start the viewer."""
        self.viewer.start()
        return self

    def __exit__(self, *args: Any) -> None:
        """Inspect the final images after a clean run, then close the viewer."""
        try:
            if args[0] is None:
                self._record()
        finally:
            self.viewer.__exit__(*args)

    @property
    def alive(self) -> bool:
        """Inspect the latest images before the example's next step."""
        self._record()
        return self.viewer.alive

    def _record(self) -> None:
        capture = self.scene.read_capture_id()
        if capture > self.seen:
            self.seen = capture
            frame = self.viewer.read_frame(source_id=self.scene.source_id)
            pixels = frame.read_pixels()
            if pixels.shape[:2] != (240, 320) or pixels[..., :3].max() == pixels[..., :3].min():
                raise AssertionError("Expected a visible cube in the 320 by 240 scene image")
            self.captures["Scene"].append(frame.frame_id)
        drawn = RecordingCanvas.instances[-1].read()
        if drawn is None:
            return
        frame = self.viewer.read_frame(source_id=self.drawn.source_id)
        if frame.frame_id != drawn.frame_id:
            raise AssertionError(f"The canvas viewport showed frame {frame.frame_id}, not the newest {drawn.frame_id}")
        pixels = frame.read_pixels()
        if pixels[..., :3].max() == pixels[..., :3].min():
            raise AssertionError("Expected stripes in the canvas image")
        # The source records the newest frame its callback returned as the viewport's publication.
        if self.drawn.read_publication() != (0, frame.frame_id):
            raise AssertionError(f"Unexpected canvas publication {self.drawn.read_publication()}")
        self.captures["Canvas"].append(frame.frame_id)


def main() -> None:
    """Require the scene and the canvas viewport to show advancing, nonempty images.

    Raises:
        AssertionError: A viewport did not show advancing frames.
    """
    viewer_type = example.Viewer
    captures: dict[str, list[int]] = {"Scene": [], "Canvas": []}

    def create_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(viewer_type(*args, **kwargs), list(args[0]), captures)

    with patch.object(example, "Viewer", create_viewer), patch.object(example, "Canvas", RecordingCanvas):
        example.main()
    for label, frame_ids in captures.items():
        if len(frame_ids) < 2 or frame_ids != sorted(set(frame_ids)):
            raise AssertionError(f"The {label} viewport did not show advancing frames: {frame_ids}")
    print("Scene and callback viewport test passed.")


if __name__ == "__main__":
    main()
