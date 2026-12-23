# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Validate rendered images after the example's scheduled rendering completes."""

from __future__ import annotations

import argparse
from typing import Any
from unittest.mock import patch

import main as example


class RecordingViewer:
    """Inspect completed images while forwarding the example's viewer lifecycle.

    Args:
        viewer: Viewer created by the example.
        viewport: Source of completed renders.
        captures: Destination for observed frame identifiers.
    """

    def __init__(self, viewer: Any, viewport: Any, captures: list[int]) -> None:
        self.viewer = viewer
        self.viewport = viewport
        self.captures = captures
        self.capture_id = 0

    def __getattr__(self, name: str) -> Any:
        """Forward viewer attributes."""
        return getattr(self.viewer, name)

    def __enter__(self) -> RecordingViewer:
        """Start the viewer."""
        self.viewer.start()
        return self

    def __exit__(self, *args: Any) -> None:
        """Inspect the final completed image and close the viewer."""
        try:
            if args[0] is None:
                self._record()
        finally:
            self.viewer.__exit__(*args)

    @property
    def alive(self) -> bool:
        """Inspect the last completed image and report window liveness."""
        self._record()
        return self.viewer.alive

    def _record(self) -> None:
        if self.viewport.read_capture_id() <= self.capture_id:
            return
        self.capture_id = self.viewport.read_capture_id()
        frame = self.viewer.read_frame()
        if self.viewport.read_capture_id() != self.capture_id:
            raise AssertionError("Observing the image unexpectedly rendered another frame")
        pixels = frame.read_pixels()
        if pixels.shape[:2] != (240, 320) or pixels[..., :3].max() == pixels[..., :3].min():
            raise AssertionError("Expected a visible cube in a 320 by 240 image")
        self.captures.append(frame.frame_id)


def main() -> None:
    """Run the normal example and inspect images without replacing simulation ownership.

    Raises:
        RuntimeError: The scheduled viewers did not receive advancing renderer frames.
    """
    viewer_type = example.Viewer
    captures: list[int] = []

    def create_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(viewer_type(*args, **kwargs), args[0], captures)

    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--backend", default="lite.gl")
    args, _ = parser.parse_known_args()

    from isaacsim.rendering import manager

    make_renderer = manager.make_renderer

    def check_renderer(config: Any) -> Any:
        renderer = make_renderer(config)
        try:
            if args.backend == "lite.gl":
                from isaacsim.rendering.lite.gl import GlConfig as ExpectedConfig
            else:
                from isaacsim.rendering.full.rtx import RtxConfig as ExpectedConfig

            if renderer.provider_config.library != ExpectedConfig().library:
                raise RuntimeError(f"Unexpected provider for {args.backend}")
        except BaseException:
            renderer.close()
            raise
        return renderer

    with (
        patch.object(example, "Viewer", create_viewer),
        patch.object(manager, "make_renderer", side_effect=check_renderer) as create_renderer,
    ):
        example.main()
        create_renderer.assert_called_once()
    # Match the example's run length: headless runs default to 300 frames; desktop runs end with the window.
    frame_count = args.frames if args.frames is not None else (300 if args.headless else None)
    if captures != sorted(set(captures)) or (frame_count is None and len(captures) < 2):
        raise RuntimeError(f"Expected advancing renderer frames, observed {captures}")
    # The example polls once before each later step and once at exit, so every step must add one capture.
    if frame_count is not None and len(captures) != frame_count:
        raise RuntimeError(f"Expected one advancing renderer frame per step, observed {captures}")
    print("Scheduled viewport rendering test passed.")


if __name__ == "__main__":
    main()
