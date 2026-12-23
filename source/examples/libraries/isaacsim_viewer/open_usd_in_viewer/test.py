# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate file loading, relative asset composition and offscreen presentation."""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path
from typing import Any
from unittest.mock import patch

import main as example
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import StatusCode, StatusError, make_scene_root_layer
from pxr import Usd, UsdUtils


class RecordingViewer:
    """Forward to the example's viewer and record the ``frame_id`` of each new render.

    The example checks ``alive`` between simulation steps. The wrapper keeps the first and the latest frame id.
    It reads the last render again on a clean exit, because the example leaves its loop without another check.

    Args:
        viewer: Real viewer used by the example.
        viewport: Context viewport supplying its frames.
        frame_ids: Destination for the recorded frame ids.
    """

    def __init__(self, viewer: Any, viewport: Any, frame_ids: list[int]) -> None:
        self.viewer, self.viewport, self.frame_ids, self.capture = viewer, viewport, frame_ids, 0

    def __getattr__(self, name: str) -> Any:
        """Forward other attributes to the viewer."""
        return getattr(self.viewer, name)

    def __enter__(self) -> RecordingViewer:
        """Start the viewer."""
        self.viewer.start()
        return self

    def __exit__(self, *args: Any) -> None:
        """Record the final render after a clean run, then close the viewer."""
        try:
            if args[0] is None:
                self._record()
        finally:
            self.viewer.__exit__(*args)

    @property
    def alive(self) -> bool:
        """Record a newly completed render, then report window liveness."""
        self._record()
        return self.viewer.alive

    def _record(self) -> None:
        if self.viewport.read_capture_id() > self.capture:
            self.capture = self.viewport.read_capture_id()
            frame = self.viewer.read_frame()
            if self.viewport.read_capture_id() != self.capture:
                raise AssertionError("Observing the frame unexpectedly rendered another image")
            if not frame.read_pixels().size:
                raise AssertionError("The example produced no image")
            self.frame_ids.append(frame.frame_id)
            if len(self.frame_ids) > 2:
                del self.frame_ids[1]


def run_observed() -> list[int]:
    """Require completed images from the example's normal render loop.

    Returns:
        Frame ids of the first and the latest completed render.

    Raises:
        RuntimeError: The viewer produced no image.
    """
    frames: list[int] = []
    real_viewer = example.Viewer

    def recording_viewer(*args: Any, **kwargs: Any) -> RecordingViewer:
        return RecordingViewer(real_viewer(*args, **kwargs), args[0], frames)

    with patch.object(example, "Viewer", recording_viewer):
        example.main()
    if not frames:
        raise RuntimeError("The viewer produced no image")
    return frames


def main() -> None:
    """Open a referenced USD file through the normal example entry point.

    Raises:
        RuntimeError: The viewer does not author its render product, retain the source layer, look along +Z up, frame
            the geometry, present two completed renders, or leave the original file unmodified, or it accepts a
            missing USD file, a URL that OpenUSD cannot open, or a file that is not Z-up in meters and kilograms.
    """
    if "--headless" in sys.argv:
        run_observed()
        return
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        # Only the opened file's own metadata must follow the convention; a referenced layer's is not checked.
        (root / "mesh.usda").write_text('#usda 1.0\ndef Cube "Cube" {\n    double size = 2\n}\n', encoding="utf-8")
        scene = root / "scene with spaces.usda"
        contents = """#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def "ReferencedCube" (
    references = @mesh.usda@</Cube>
)
{
    double3 xformOp:translate = (3, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""
        scene.write_text(contents, encoding="utf-8")
        # The file opens as a path and as a file:// URL, whose spaces are percent-encoded.
        for source in (str(scene), scene.as_uri()):
            context = make_local_context()
            try:
                context.create_from_string(make_scene_root_layer(example.check_scene(source)).ExportToString())
                camera = example.add_viewer_camera(context)
                stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
                if not stage.GetPrimAtPath(example.PRODUCT_PATH):
                    raise RuntimeError("The viewer did not author its render product")
                sublayers = stage.GetRootLayer().subLayerPaths
                if len(sublayers) != 1 or not Path(sublayers[0]).samefile(scene):
                    raise RuntimeError(f"The viewer did not retain the source layer of {source}")
            finally:
                if context.stage_id != -1:
                    context.close()
        if camera.world_up != (0.0, 0.0, 1.0):
            raise RuntimeError("The viewer camera does not look along +Z up")
        if not all(
            math.isclose(value, expected, abs_tol=1e-6)
            for value, expected in zip(camera.target, (3, 0, 0), strict=True)
        ):
            raise RuntimeError("The camera did not frame the relatively referenced geometry")
        with patch.object(sys, "argv", ["main.py", str(scene), "--headless", "--frames", "2"]):
            frames = run_observed()
        if len(frames) != 2 or frames[1] <= frames[0]:
            raise RuntimeError("The viewer did not present two completed renders")
        if scene.read_text(encoding="utf-8") != contents:
            raise RuntimeError("Viewing modified the original USD file")
        with patch.object(sys, "argv", ["main.py", str(root / "missing.usda"), "--headless"]):
            try:
                example.main()
            except FileNotFoundError:
                pass
            else:
                raise RuntimeError("The viewer accepted a missing USD file")
        # A URL that OpenUSD cannot open is reported, not composed as an empty scene.
        with patch.object(sys, "argv", ["main.py", "http://127.0.0.1:1/scene.usda", "--headless"]):
            try:
                example.main()
            except RuntimeError as error:
                if "Could not open USD source" not in str(error):
                    raise RuntimeError(f"The viewer reported an unreachable URL unclearly: {error}") from None
            else:
                raise RuntimeError("The viewer accepted a URL that OpenUSD cannot open")
        # A file that is Y-up, in centimeters or grams, or authors no metadata, gives a stage that the simulation stage
        # convention refuses when the example finalizes it, before anything renders.
        for name, metadata in (
            ("y_up", 'upAxis = "Y"\n    metersPerUnit = 1'),
            ("centimeters", 'upAxis = "Z"\n    metersPerUnit = 0.01'),
            ("grams", 'upAxis = "Z"\n    metersPerUnit = 1\n    kilogramsPerUnit = 0.001'),
            ("unauthored", None),
        ):
            refused = root / f"{name}.usda"
            header = "" if metadata is None else f"(\n    {metadata}\n)\n"
            refused.write_text(f'#usda 1.0\n{header}def Cube "Cube" {{\n}}\n', encoding="utf-8")
            with patch.object(sys, "argv", ["main.py", str(refused), "--headless"]):
                try:
                    example.main()
                except StatusError as error:
                    convention = 'simulation stages require upAxis = "Z", metersPerUnit = 1, kilogramsPerUnit = 1'
                    if error.code != StatusCode.INVALID_ARGUMENT or convention not in str(error):
                        raise RuntimeError(f"The refusal of {name} does not name the convention: {error}") from None
                else:
                    raise RuntimeError(f"The viewer accepted a stage that is not Z-up in meters: {name}")
    print("USD file viewer test passed.")


if __name__ == "__main__":
    main()
