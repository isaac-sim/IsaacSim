# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render multiple camera views together and extract RGB images, 2D bounding boxes, and semantic labels.

Write each camera's frames to its own directory so images and annotations remain associated with their source
camera.
"""

from __future__ import annotations

import argparse
import math
import tempfile
from pathlib import Path
from typing import Any

from isaacsim.client.prims import Camera
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube, Sphere
from isaacsim.client.stage import Stage
from isaacsim.client.utils.semantics import add_labels
from isaacsim.common.system import output_directory
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.rendering.full.rtx import RENDERER_ID, RtxConfig
from isaacsim.sensors.outputs import SIMPLE_FIELD, OutputSelection, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider
from isaacsim.simulation import Period, RationalRate, make_simulation
from ovannotators import BasicWriter, BasicWriterConfig, DiskBackend, DiskBackendConfig
from pxr import Gf

RENDER_VAR_NAMES = ["LdrColor", "SemanticBoundingBox2DTight", "SemanticIdMap"]
# The fields of the composite outputs. The sensor participant publishes each field of a composite output on its own.
COMPOSITE_FIELDS = {
    "SemanticBoundingBox2DTight": ["id", "semantic_id", "extent", "valid_count"],
    "SemanticIdMap": ["id", "label_offsets", "label_data"],
}
FRAME_RATE = 60
BASE_CAMERA_TRANSLATION = (5.0, 5.0, 5.0)


def _ring_camera_pose(index: int, num_cameras: int) -> tuple[list[float], list[float]]:
    """Place a camera on the ring and aim it at the origin.

    Args:
        index: Camera index.
        num_cameras: Number of cameras in the ring.

    Returns:
        Translation and orientation, ordered xyzw.
    """
    angle = 2.0 * math.pi * index / num_cameras
    cosine, sine = math.cos(angle), math.sin(angle)
    x, y, z = BASE_CAMERA_TRANSLATION
    eye = Gf.Vec3d(cosine * x - sine * y, sine * x + cosine * y, z)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    return list(eye), [*orientation.GetImaginary(), orientation.GetReal()]


def _author_scene(context: LocalContext, render_product_paths: list[str]) -> None:
    """Author a labelled cube and sphere, a ring of cameras, and one render product per camera.

    Args:
        context: Local context in its authoring phase.
        render_product_paths: Render product paths, one per camera.
    """
    context.create()
    Stage(context).define_prim("/World")
    DomeLight.define(context, "/World/DomeLight").set_intensities([800.0])
    Cube.define(context, "/World/Cube", sizes=0.8).set_local_poses(translations=[0.6, 0.0, 0.4])
    Sphere.define(context, "/World/Sphere", radii=0.4).set_local_poses(translations=[-0.6, 0.0, 0.4])
    add_labels(context, "/World/Cube", labels="cube")
    add_labels(context, "/World/Sphere", labels="sphere")
    num_cameras = len(render_product_paths)
    camera_paths = [f"/World/Camera_{index}" for index in range(num_cameras)]
    poses = [_ring_camera_pose(index, num_cameras) for index in range(num_cameras)]
    cameras = Camera.define(context, camera_paths)
    # CameraSensor.define authors only the camera outputs it catalogs, not these annotator RenderVars, so the cameras
    # and their products are authored here, and wrapped as camera sensors for its frame rate.
    cameras.apply_api("OmniSensorAPI")
    cameras.set_local_poses(
        translations=[translation for translation, _ in poses], orientations=[orientation for _, orientation in poses]
    )
    # Each camera gets its own render product with the same RenderVars.
    products = RenderProduct.define(context, render_product_paths, source_names=RENDER_VAR_NAMES)
    products.set_resolutions([640, 480])
    products.set_camera_paths(camera_paths)
    products.set_publication(provider=RENDERER_ID)
    # Each camera samples at its own frame rate.
    CameraSensor(context, camera_paths, product_paths=render_product_paths).set_frame_rates(RationalRate(FRAME_RATE))


def _writer_inputs(context: LocalContext, product: str) -> dict[str, Any]:
    """Read one product's newest frame of each RenderVar in the form BasicWriter takes.

    A simple output is its array. A composite output is its named tensors, the form ``OvrtxOutput`` returns without
    decoding, which BasicWriter decodes.

    Args:
        context: Local context over the stage that the sensor participant published the frames to.
        product: RenderProduct path.

    Returns:
        The frame's RenderVars by source name.

    Raises:
        RuntimeError: A RenderVar has no valid frame.
    """
    selections = [
        OutputSelection(f"{product}/{name}", COMPOSITE_FIELDS.get(name, [SIMPLE_FIELD])) for name in RENDER_VAR_NAMES
    ]
    inputs: dict[str, Any] = {}
    for name, frame in zip(RENDER_VAR_NAMES, read_output_frames(context, selections).frames, strict=True):
        if not frame.valid:
            raise RuntimeError(f"{product}/{name} has no valid frame: it is {frame.status.name.lower()}.")
        if name in COMPOSITE_FIELDS:
            inputs[name] = {"tensors": {field: frame.field(field).numpy() for field in COMPOSITE_FIELDS[name]}}
        else:
            inputs[name] = frame.field().numpy()
    return inputs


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
    parser.add_argument("--num-cameras", type=_positive_int, default=3, help="Number of cameras around the scene.")
    parser.add_argument("--num-frames", type=_positive_int, default=2, help="Number of frames per camera.")
    parser.add_argument("--output", type=Path, default=None, help="Dataset directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    destination = args.output or Path(tempfile.mkdtemp(prefix="multiple_cameras_"))
    try:
        with output_directory(destination, owner="sdg.multiple_cameras", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output_dir: Path, args: argparse.Namespace) -> None:
    """Render a ring of camera sensors with one participant and write each camera to its own folder.

    Args:
        output_dir: Directory for this run.
        args: Parsed example options.
    """
    # Each camera has its own render product, writer, and backend.
    render_product_paths = [f"/Render/Product_{index}" for index in range(args.num_cameras)]
    writers = {path: BasicWriter(BasicWriterConfig(render_vars=RENDER_VAR_NAMES)) for path in render_product_paths}
    backends = {
        path: DiskBackend(DiskBackendConfig(root_dir=output_dir / f"camera_{index}"))
        for index, path in enumerate(render_product_paths)
    }
    context = make_local_context()
    simulation = None
    try:
        _author_scene(context, render_product_paths)
        context.finalize()
        rate = RationalRate(FRAME_RATE)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        simulation.create()
        # One sensor participant renders every camera's product with one renderer step at each frame time.
        cameras = make_participant(
            context=context,
            rate=rate,
            name="isaacsim.examples.multiple_cameras",
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )
        simulation.attach_participant("cameras", cameras, position=1)
        period = Period(rate)
        for frame_id in range(args.num_frames):
            # The cameras render no frame at time zero, so frame 0 is the first frame time.
            simulation.step_to(period.time_at(frame_id + 1))
            for path in render_product_paths:
                frame_data = _writer_inputs(context, path)
                writers[path].write_frame(frame_id, frame_data, backends[path])
                boxes = int(frame_data["SemanticBoundingBox2DTight"]["tensors"]["valid_count"][0])
                print(f"Frame {frame_id} {path}: {boxes} boxes")
        for path, writer in writers.items():
            writer.finalize(backends[path])
    finally:
        if simulation is not None:
            simulation.close()
        if context.stage_id != -1:
            context.close()
    for index, backend in enumerate(backends.values()):
        print(f"camera_{index}: {len(backend.list())} files")
    print(f"Captured {args.num_frames} frames from each of {args.num_cameras} cameras.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
