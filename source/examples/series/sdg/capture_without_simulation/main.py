# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Capture an initial scene and randomize a cube without advancing the scene's time."""

from __future__ import annotations

import argparse
import json
import tempfile
from contextlib import ExitStack
from pathlib import Path

import numpy as np
import ovrtx
from isaacsim.client.prims import Camera
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.usd.ovstage import borrow_stage
from ovannotators import BasicWriter, BasicWriterConfig, DiskBackend, DiskBackendConfig, OvrtxOutput
from pxr import Gf

CAMERA = "/World/Camera"
CUBE = "/World/Cube"
PRODUCT = "/Render/Product"
RESOLUTION = (640, 480)
RENDER_VARS = ["LdrColor"]
INITIAL_POSITION = (0.0, 0.0, 0.2)
INITIAL_COLOR = (0.85, 0.12, 0.08)


def _author_scene(context: LocalContext) -> Cube:
    """Author a lit cube, ground, and RGB render product."""
    Stage(context).define_prim("/World")
    DomeLight.define(context, "/World/Light").set_intensities([800.0])
    ground = Cube.define(context, "/World/Ground", sizes=1.0, colors=[(0.26, 0.26, 0.26)])
    ground.set_local_poses(translations=[0.0, 0.0, -0.05])
    ground.set_local_scales([6.0, 6.0, 0.1])
    cube = Cube.define(context, CUBE, sizes=0.4, colors=[INITIAL_COLOR])
    cube.set_local_poses(translations=INITIAL_POSITION)

    camera = Camera.define(context, CAMERA)
    eye = Gf.Vec3d(2.72, -3.57, 3.125)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0, 0.0, 0.15), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])
    product = RenderProduct.define(context, PRODUCT, source_names=RENDER_VARS)
    product.set_resolutions(RESOLUTION)
    product.set_camera_paths(CAMERA)
    return cube


def _write_rgb(
    renderer: ovrtx.Renderer, ordinal: int, writer: BasicWriter, backend: DiskBackend, frame_id: int
) -> None:
    """Render and save one independent RGB image at renderer time zero.

    The frame buffers belong to the renderer. They are released when this function returns.

    Args:
        renderer: Renderer attached to the authored stage.
        ordinal: Committed stage revision to capture.
        writer: Writer configured to save RGB images.
        backend: Writer destination.
        frame_id: Unique dataset frame identifier.

    Raises:
        RuntimeError: If OVRTX does not return exactly one frame at time zero.
    """
    # Each capture is an independent exposure. Keep its first-frame render quality.
    renderer.clear_history([PRODUCT], first_frame_quality=True)
    # This camera requests an image on each render step. A zero delta keeps its clock fixed.
    result = renderer.step(render_products={PRODUCT}, delta_time=0.0, ordinal=ordinal)
    frames = result[PRODUCT].frames
    if len(frames) != 1 or frames[0].start_time != 0.0 or frames[0].end_time != 0.0:
        raise RuntimeError(f"Expected one camera frame at time zero for capture {frame_id}.")
    pixels = OvrtxOutput().extract(frames[0], "LdrColor", device="cpu")
    writer.write_frame(frame_id, {"LdrColor": pixels}, backend)


def main() -> None:
    """Run the example in a dedicated output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--num-variants", type=int, default=5, help="Number of captures after the initial scene.")
    parser.add_argument("--seed", type=int, default=7, help="Seed for the cube positions and colors.")
    parser.add_argument("--output", type=Path, help="Dataset directory. Defaults to a new temporary directory.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    if args.num_variants < 0 or args.seed < 0:
        parser.error("--num-variants and --seed must be non-negative.")
    destination = args.output or Path(tempfile.mkdtemp(prefix="capture_without_simulation_"))
    try:
        with output_directory(destination, owner="sdg.capture_without_simulation", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output: Path, args: argparse.Namespace) -> None:
    """Save frame zero and seeded RGB variants with the same scene time.

    Args:
        output: Directory for this run.
        args: Parsed example options.

    Raises:
        RuntimeError: If a renderer step does not return one camera frame at time zero.
    """
    # The first capture is the authored scene. Each later capture moves and recolors the cube.
    rng = np.random.default_rng(args.seed)
    variants = [(INITIAL_POSITION, INITIAL_COLOR)]
    for _ in range(args.num_variants):
        x, y = rng.uniform(-0.5, 0.5, size=2).tolist()
        variants.append(((x, y, INITIAL_POSITION[2]), tuple(rng.uniform(0.06, 0.9, size=3).tolist())))

    backend = DiskBackend(DiskBackendConfig(root_dir=output))
    writer = BasicWriter(BasicWriterConfig(render_vars=RENDER_VARS))
    captures = []

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        cube = _author_scene(context)
        context.finalize()

        # Render the authored stage directly, without creating a Simulation or playing USD animation.
        stage = borrow_stage(context.stage_pointer)
        renderer = ovrtx.Renderer()
        cleanup.callback(renderer.destroy)
        renderer.attach_ovstage(stage)
        cleanup.callback(renderer.detach_ovstage)

        for frame_id, (position, color) in enumerate(variants):
            cube.set_local_poses(translations=position)
            cube.set_display_colors([color])
            # The context commits the edits. Render the latest committed scene revision.
            with stage.get_attribute_write_floor() as query:
                ordinal = query.fetch()
            _write_rgb(renderer, ordinal, writer, backend, frame_id)
            captures.append(
                {
                    "frame_id": frame_id,
                    "time_s": 0.0,
                    "stage_ordinal": ordinal,
                    "cube_position": position,
                    "cube_color": color,
                }
            )
        writer.finalize(backend)

    backend.write("captures.jsonl", "".join(json.dumps(capture) + "\n" for capture in captures).encode("utf-8"))
    print(f"Saved {len(captures)} RGB captures at scene time zero.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
