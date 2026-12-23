# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Save rendered images, segmentation masks, bounding boxes, camera parameters, and ID maps with ``BasicWriter``.

Render each frame with a camera sensor, read the requested outputs, and let the writer encode and save them.
"""

from __future__ import annotations

import argparse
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

# Renderer outputs grouped by how BasicWriter encodes them on disk.
RENDER_VAR_NAMES = [
    # Image and depth outputs become PNG or EXR files, plus colorized PNG previews.
    "LdrColor",
    "HdrColor",
    "DistanceToCameraSD",
    "DistanceToImagePlaneSD",
    "NormalSD",
    "TargetMotionSD",
    "Camera3dPositionSD",
    "DiffuseAlbedoSD",
    # Segmentation outputs become NPY arrays, plus colorized PNG previews.
    "SemanticSegmentation",
    "SemanticInstanceSegmentation",
    "StableIdSegmentation",
    # Decoded annotations and ID maps become JSON files.
    "SemanticBoundingBox2DTight",
    "SemanticBoundingBox2DLoose",
    "SemanticBoundingBox3D",
    "CameraParams",
    "SemanticIdMap",
    "StableIdMap",
]
# The fields of the composite outputs. The sensor participant publishes each field of a composite output on its own.
_BOX_FIELDS = ["id", "semantic_id", "extent", "valid_count"]
_ID_MAP_FIELDS = ["id", "label_offsets", "label_data"]
COMPOSITE_FIELDS = {
    "SemanticBoundingBox2DTight": _BOX_FIELDS,
    "SemanticBoundingBox2DLoose": _BOX_FIELDS,
    "SemanticBoundingBox3D": ["id", "semantic_id", "extent", "object_to_world", "valid_count"],
    "CameraParams": [
        "view_matrix",
        "projection_matrix",
        "meters_per_scene_unit",
        "render_product_resolution",
        "near_far",
        "camera_model",
        "focal_length",
        "focal_distance",
        "f_stop",
        "fov_x_radians",
        "ftheta_width",
        "ftheta_height",
        "ftheta_cx",
        "ftheta_cy",
        "ftheta_max_fov",
        "ftheta_poly_a",
        "ftheta_poly_b",
        "ftheta_poly_c",
        "ftheta_poly_d",
        "ftheta_poly_e",
        "ftheta_poly_f",
        "lens_p",
        "lens_s",
    ],
    "SemanticIdMap": _ID_MAP_FIELDS,
    "StableIdMap": _ID_MAP_FIELDS,
}
CAMERA_PATH = "/World/Camera"
RENDER_PRODUCT_PATH = "/Render/Product"
FRAME_RATE = 60


def _author_scene(context: LocalContext, render_var_names: list[str]) -> None:
    """Author a labelled cube and sphere, a camera, and a render product.

    Args:
        context: Local context in its authoring phase.
        render_var_names: Renderer output source names.
    """
    context.create()
    Stage(context).define_prim("/World")
    DomeLight.define(context, "/World/DomeLight").set_intensities([800.0])
    Cube.define(context, "/World/Cube", sizes=0.8).set_local_poses(translations=[0.6, 0.0, 0.4])
    Sphere.define(context, "/World/Sphere", radii=0.4).set_local_poses(translations=[-0.6, 0.0, 0.4])
    add_labels(context, "/World/Cube", labels="cube")
    add_labels(context, "/World/Sphere", labels="sphere")
    camera = Camera.define(context, CAMERA_PATH)
    # CameraSensor.define authors only the camera outputs it catalogs, not these annotator RenderVars, so the camera
    # and its product are authored here, and wrapped as a camera sensor for its frame rate.
    context.apply_api(CAMERA_PATH, "OmniSensorAPI")
    eye = Gf.Vec3d(5.0, 5.0, 5.0)
    view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
    orientation = view.GetInverse().ExtractRotationQuat()
    camera.set_local_poses(translations=list(eye), orientations=[*orientation.GetImaginary(), orientation.GetReal()])
    product = RenderProduct.define(context, RENDER_PRODUCT_PATH, source_names=render_var_names)
    product.set_resolutions([640, 480])
    product.set_camera_paths(CAMERA_PATH)
    product.set_publication(provider=RENDERER_ID)
    # The camera samples at its own frame rate.
    CameraSensor(context, CAMERA_PATH, product_paths=[RENDER_PRODUCT_PATH]).set_frame_rates(RationalRate(FRAME_RATE))


def _writer_inputs(context: LocalContext) -> dict[str, Any]:
    """Read the product's newest frame of each RenderVar in the form BasicWriter takes.

    A simple output is its array. A composite output is its named tensors, the form ``OvrtxOutput`` returns without
    decoding, which BasicWriter decodes.

    Args:
        context: Local context over the stage that the sensor participant published the frames to.

    Returns:
        The frame's RenderVars by source name.

    Raises:
        RuntimeError: A RenderVar has no valid frame.
    """
    selections = [
        OutputSelection(f"{RENDER_PRODUCT_PATH}/{name}", COMPOSITE_FIELDS.get(name, [SIMPLE_FIELD]))
        for name in RENDER_VAR_NAMES
    ]
    inputs: dict[str, Any] = {}
    for name, frame in zip(RENDER_VAR_NAMES, read_output_frames(context, selections).frames, strict=True):
        if not frame.valid:
            raise RuntimeError(f"{name} has no valid frame: it is {frame.status.name.lower()}.")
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
    parser.add_argument("--num-frames", type=_positive_int, default=3, help="Number of frames to write.")
    parser.add_argument("--output", type=Path, default=None, help="Dataset directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    destination = args.output or Path(tempfile.mkdtemp(prefix="save_annotators_"))
    try:
        with output_directory(destination, owner="sdg.save_annotators", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output_dir: Path, args: argparse.Namespace) -> None:
    """Write the requested renderer outputs for several frames with BasicWriter.

    Args:
        output_dir: Directory for this run.
        args: Parsed example options.
    """
    # DiskBackend owns the output root. BasicWriter encodes each frame into a numbered directory.
    backend = DiskBackend(DiskBackendConfig(root_dir=output_dir))
    writer = BasicWriter(BasicWriterConfig(render_vars=RENDER_VAR_NAMES, colorize=True))
    context = make_local_context()
    simulation = None
    try:
        _author_scene(context, RENDER_VAR_NAMES)
        context.finalize()
        rate = RationalRate(FRAME_RATE)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        simulation.create()
        # The sensor participant renders the camera through a renderer of its own and publishes each RenderVar.
        camera = make_participant(
            context=context,
            rate=rate,
            name="isaacsim.examples.save_annotators",
            providers={RENDERER_ID: make_render_provider(RtxConfig())},
        )
        simulation.attach_participant("camera", camera, position=1)
        period = Period(rate)
        for frame_id in range(args.num_frames):
            # The camera renders no frame at time zero, so frame 0 is the first frame time.
            simulation.step_to(period.time_at(frame_id + 1))
            writer.write_frame(frame_id, _writer_inputs(context), backend)
            print(f"Wrote frame {frame_id}")
        # Flush buffered writer output to the backend.
        writer.finalize(backend)
    finally:
        if simulation is not None:
            simulation.close()
        if context.stage_id != -1:
            context.close()

    written_files = sorted(name for name in backend.list() if name != ".isaacsim-output")
    print(f"Wrote {len(written_files)} files, including:")
    for file_name in written_files[: len(written_files) // args.num_frames]:
        print(f"  {file_name}")
    print(f"Saved {len(RENDER_VAR_NAMES)} annotators for {args.num_frames} frames.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
