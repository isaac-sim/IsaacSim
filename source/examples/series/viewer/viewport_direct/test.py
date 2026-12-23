# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify the direct example presents images without rendering during observation."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example


class ImageViewer:
    """Forward to the example's viewer and check each new render before the example's next control step.

    The example calls ``renderer.render()`` itself, so a read must not render another frame. The wrapper
    reads the last render again on a clean exit, because the example leaves its loop without another control step.

    Args:
        viewer: Real viewer used by the example.
        viewport: Context viewport supplying its frames.
        frame_ids: Destination for the frame ids of the completed renders.
    """

    def __init__(self, viewer: Any, viewport: Any, frame_ids: list[int]) -> None:
        self.viewer, self.viewport, self.frame_ids, self.capture = viewer, viewport, frame_ids, 0

    def __getattr__(self, name: str) -> Any:
        """Forward other attributes to the viewer."""
        return getattr(self.viewer, name)

    def __enter__(self) -> ImageViewer:
        """Start the viewer."""
        self.viewer.start()
        return self

    def __exit__(self, *args: Any) -> None:
        """Read the final render after a clean run, then close the viewer."""
        try:
            if args[0] is None:
                self._read()
        finally:
            self.viewer.__exit__(*args)

    def control(self, *, interval: float = 0.0) -> bool:
        """Read the preceding render, then apply the next viewer interaction.

        Args:
            interval: Requested wall-clock pacing interval.

        Returns:
            Whether the viewer remains open.
        """
        self._read()
        return self.viewer.control(interval=interval)

    def _read(self) -> None:
        capture = self.viewport.read_capture_id()
        if capture <= self.capture:
            return
        self.capture = capture
        frame = self.viewer.read_frame()
        if self.viewport.read_capture_id() != capture:
            raise AssertionError("Reading the example's image unexpectedly rendered another frame")
        pixels = frame.read_pixels()
        if pixels.shape[:2] != (240, 320) or pixels[..., :3].max() == pixels[..., :3].min():
            raise AssertionError("Expected a visible cube in a 320 by 240 image")
        self.frame_ids.append(frame.frame_id)


def main() -> None:
    """Require advancing, nonempty images produced by the example's own render calls.

    Raises:
        AssertionError: The viewer did not receive advancing frames.
    """
    viewer_type = example.Viewer
    frames: list[int] = []

    def create_viewer(*args: Any, **kwargs: Any) -> ImageViewer:
        return ImageViewer(viewer_type(*args, **kwargs), args[0], frames)

    with patch.object(example, "Viewer", create_viewer):
        example.main()
    if len(frames) < 2 or frames[-1] <= frames[0]:
        raise AssertionError("The direct viewer did not receive advancing frames")
    print("Direct viewport rendering test passed.")


if __name__ == "__main__":
    main()
