# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify that one viewer shows advancing images from both the OpenGL and the OVRTX viewport."""

from __future__ import annotations

from typing import Any
from unittest.mock import patch

import main as example


class RecordingViewer:
    """Inspect each viewport's completed images while forwarding the example's viewer lifecycle.

    Scheduled participants render, so reading an image must not render another one.

    Args:
        viewer: Real viewer used by the example.
        viewports: Viewports given to the viewer, in order.
        captures: Destination for the frame ids of each viewport's completed renders, by label.
    """

    def __init__(self, viewer: Any, viewports: list[Any], captures: dict[str, list[int]]) -> None:
        self.viewer, self.viewports, self.captures = viewer, viewports, captures
        self.seen = {viewport.label: 0 for viewport in viewports}
        self.products = {viewport.label: viewport.source.product for viewport in viewports}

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
        """Inspect the latest completed images before the example's next step."""
        self._record()
        return self.viewer.alive

    def _record(self) -> None:
        for viewport in self.viewports:
            capture = viewport.read_capture_id()
            if capture <= self.seen[viewport.label]:
                continue
            self.seen[viewport.label] = capture
            frame = self.viewer.read_frame(source_id=viewport.source_id)
            if viewport.read_capture_id() != capture:
                raise AssertionError("Reading the example's image unexpectedly rendered another frame")
            pixels = frame.read_pixels()
            if pixels.shape[:2] != (240, 320) or pixels[..., :3].max() == pixels[..., :3].min():
                raise AssertionError(f"Expected a visible cube in the 320 by 240 {viewport.label} image")
            self.captures[viewport.label].append(frame.frame_id)


def main() -> None:
    """Require both renderers to publish advancing, nonempty images to their own viewports.

    Raises:
        AssertionError: A viewport did not receive advancing frames.
    """
    viewer_type = example.Viewer
    captures: dict[str, list[int]] = {"OpenGL": [], "OVRTX": []}
    viewers: list[RecordingViewer] = []
    rendered: dict[str, list[str]] = {}

    def create_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        viewers.append(RecordingViewer(viewer_type(*args, **kwargs), list(args[0]), captures))
        return viewers[-1]

    make_renderer = example.manager.make_renderer

    def create_renderer(config: Any) -> Any:
        label = "OpenGL" if isinstance(config.provider_config, example.gl.GlConfig) else "OVRTX"
        rendered[label] = list(config.render_products)
        return make_renderer(config)

    with (
        patch.object(example, "Viewer", create_viewer),
        patch.object(example.manager, "make_renderer", create_renderer),
    ):
        example.main()
    # Each viewport shows the product that the renderer it is labeled after renders, and only that renderer.
    for label, product in viewers[0].products.items():
        if rendered[label] != [product]:
            raise AssertionError(f"The {label} viewport shows {product}, but its renderer renders {rendered[label]}")
    for label, frame_ids in captures.items():
        if len(frame_ids) < 2 or frame_ids != sorted(set(frame_ids)):
            raise AssertionError(f"The {label} viewport did not receive advancing frames: {frame_ids}")
    print("OpenGL and OVRTX viewport rendering test passed.")


if __name__ == "__main__":
    main()
