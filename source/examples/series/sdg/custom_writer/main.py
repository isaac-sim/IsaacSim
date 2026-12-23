# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Register a custom writer that saves per-frame bounding-box counts, labels, and minimum and mean depth.

Compute these values from the extracted depth and labelled bounding boxes, then pass the same captured data to the
COCO writer to also save RGB images and bounding-box annotations.
"""

from __future__ import annotations

import argparse
import json
import tempfile
from pathlib import Path
from typing import Any, ClassVar

import numpy as np
import ovrtx
from isaacsim.client.prims import Camera
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.shapes import Cube, Sphere
from isaacsim.client.stage import Stage
from isaacsim.client.utils.semantics import add_labels
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.usd.ovstage import borrow_stage
from ovannotators import Backend, DiskBackend, DiskBackendConfig, MissingRenderVarError, OvrtxOutput, WriterRegistry
from pxr import Gf

CAMERA_PATH = "/World/Camera"
RENDER_PRODUCT_PATH = "/Render/Product"


@WriterRegistry.register
class SceneSummaryWriter:
    """Record bounding-box counts, labels, and minimum and mean positive depth in ``scene_summary.jsonl``."""

    #: Registry name used to create this writer.
    name: ClassVar[str] = "scene_summary"
    #: RenderVars required to compute the per-frame object and depth statistics.
    required_render_vars: ClassVar[frozenset[str]] = frozenset(
        {"DistanceToCameraSD", "SemanticBoundingBox2DTight", "SemanticIdMap"}
    )

    def __init__(self) -> None:
        self._records: list[dict[str, Any]] = []
        self._finalized = False

    def write_frame(self, frame_id: int, render_vars: dict[str, Any], backend: Backend) -> None:
        """Buffer the frame ID, bounding-box count, labels, and minimum and mean finite positive depth.

        Depth values are in metres; both depth statistics are ``None`` when no valid pixels remain.

        Args:
            frame_id: Sequential frame identifier.
            render_vars: Extracted RenderVar mapping from ``OvrtxOutput``.
            backend: Storage backend for any per-frame files.

        Raises:
            MissingRenderVarError: If a required RenderVar is missing from ``render_vars``.
        """
        del backend
        for var_name in self.required_render_vars:
            if var_name not in render_vars:
                raise MissingRenderVarError(self.name, var_name, frame_id)

        # Convert host Warp depth to NumPy and exclude non-finite or non-positive pixels from min/mean.
        depth = render_vars["DistanceToCameraSD"].numpy()
        finite_depth = depth[np.isfinite(depth) & (depth > 0.0)]

        # `SemanticBoundingBox2DTight` is a structured array. `SemanticIdMap` maps its IDs to labels.
        boxes_2d = render_vars["SemanticBoundingBox2DTight"]
        id_map = render_vars["SemanticIdMap"]
        labels = [id_map.get(int(record["semantic_id"][0]), "unknown") for record in boxes_2d]

        self._records.append(
            {
                "frame_id": frame_id,
                "num_objects": len(boxes_2d),
                "labels": sorted(labels),
                "min_depth_m": round(float(finite_depth.min()), 3) if finite_depth.size else None,
                "mean_depth_m": round(float(finite_depth.mean()), 3) if finite_depth.size else None,
            }
        )

    def finalize(self, backend: Backend) -> None:
        """Write one JSON record per buffered frame to ``scene_summary.jsonl``.

        Subsequent calls do nothing after the first successful write.

        Args:
            backend: Destination storage backend.
        """
        if self._finalized:
            return
        payload = "\n".join(json.dumps(record) for record in self._records) + "\n"
        backend.write("scene_summary.jsonl", payload.encode())
        self._finalized = True


def _author_scene(context: LocalContext, render_var_names: list[str]) -> None:
    """Author a labelled red cube and blue sphere, a camera, and a render product.

    Args:
        context: Local context in its authoring phase.
        render_var_names: Renderer output source names.
    """
    context.create()
    Stage(context).define_prim("/World")
    DomeLight.define(context, "/World/DomeLight").set_intensities([800.0])
    cube = Cube.define(context, "/World/Cube", sizes=0.8)
    cube.set_local_poses(translations=[0.6, 0.0, 0.4])
    cube.set_display_colors("tab:red")
    sphere = Sphere.define(context, "/World/Sphere", radii=0.4)
    sphere.set_local_poses(translations=[-0.6, 0.0, 0.4])
    sphere.set_display_colors("tab:blue")
    add_labels(context, "/World/Cube", labels="cube")
    add_labels(context, "/World/Sphere", labels="sphere")
    camera = Camera.define(context, CAMERA_PATH)
    eye = Gf.Vec3d(5.0, 5.0, 5.0)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])
    product = RenderProduct.define(context, RENDER_PRODUCT_PATH, source_names=render_var_names)
    product.set_resolutions([640, 480])
    product.set_camera_paths(CAMERA_PATH)


def _positive_int(value: str) -> int:
    """Parse a positive command-line count.

    Args:
        value: Command-line value.

    Returns:
        Positive count.

    Raises:
        argparse.ArgumentTypeError: If the count is not positive.
    """
    count = int(value)
    if count <= 0:
        raise argparse.ArgumentTypeError("The count must be positive.")
    return count


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--num-frames", type=_positive_int, default=3, help="Number of frames to write.")
    parser.add_argument("--output", type=Path, default=None, help="Dataset directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    destination = args.output or Path(tempfile.mkdtemp(prefix="custom_writer_"))
    try:
        with output_directory(destination, owner="sdg.custom_writer", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output_dir: Path, args: argparse.Namespace) -> None:
    """Render several frames and feed each extracted frame to both a custom writer and COCOWriter.

    Args:
        output_dir: Directory for this run.
        args: Parsed example options.
    """
    # Create the registered custom writer and the built-in COCO writer through WriterRegistry.
    summary_writer = WriterRegistry.create("scene_summary")
    coco_writer = WriterRegistry.create("coco")
    render_var_names = sorted(summary_writer.required_render_vars | coco_writer.required_render_vars)
    backend = DiskBackend(DiskBackendConfig(root_dir=output_dir))
    extractor = OvrtxOutput()

    context = make_local_context()
    renderer = None
    renderer_attached = False
    results = frame_data = None
    try:
        _author_scene(context, render_var_names)
        context.finalize()
        renderer = ovrtx.Renderer()
        # The context owns the stage. The renderer gets a view that never destroys it.
        renderer.attach_ovstage(borrow_stage(context.stage_pointer))
        renderer_attached = True
        for frame_id in range(args.num_frames):
            results = renderer.step(render_products={RENDER_PRODUCT_PATH}, delta_time=1.0 / 60.0, ordinal=1)
            frame_data = extractor.extract_all(
                results[RENDER_PRODUCT_PATH].frames[-1], var_names=render_var_names, device="cpu"
            )
            summary_writer.write_frame(frame_id, frame_data, backend)
            coco_writer.write_frame(frame_id, frame_data, backend)

        summary_writer.finalize(backend)
        coco_writer.finalize(backend)
    finally:
        # Extracted arrays borrow renderer buffers. Release them before detaching the stage.
        results = frame_data = None
        if renderer_attached:
            renderer.detach_ovstage()
        if renderer is not None:
            renderer.destroy()
        if context.stage_id != -1:
            context.close()

    summary_lines = backend.read("scene_summary.jsonl").decode().strip().splitlines()
    for line in summary_lines:
        print(f"  {line}")
    print(f"Wrote {len(summary_lines)} custom summary records and COCO annotations.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
