# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Write the same rendered scene in dataset formats including COCO, BOP, CenterPose, DOPE, and YCB-Video.

Combine the writers' required renderer outputs, extract each frame once, and pass that data to every writer, with a
separate output directory for each format.
"""

from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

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
from ovannotators import (
    CenterPoseWriterConfig,
    DiskBackend,
    DiskBackendConfig,
    DOPEWriterConfig,
    OvrtxOutput,
    WriterRegistry,
    YCBVideoWriterConfig,
    describe_requirements,
    list_profiles,
)
from pxr import Gf

CAPTURE_FPS = 24
CAMERA_PATH = "/World/Camera"
RENDER_PRODUCT_PATH = "/Render/Product"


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
    parser.add_argument(
        "--writers",
        nargs="+",
        choices=WriterRegistry.list_names(),
        default=None,
        help="Writer registry names. Defaults to every registered frame writer.",
    )
    parser.add_argument("--num-frames", type=_positive_int, default=24, help="Number of frames to write at 24 fps.")
    parser.add_argument("--output", type=Path, default=None, help="Dataset directory. Defaults to a new temporary one.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Delete all files in this example's output directory before writing. No backup is made.",
    )
    args = parser.parse_args()
    destination = args.output or Path(tempfile.mkdtemp(prefix="dataset_writers_"))
    try:
        with output_directory(destination, owner="sdg.dataset_writers", overwrite=args.overwrite) as output:
            _write(output, args)
    except FileExistsError as error:
        parser.error(str(error))
    print(f"Output directory: {destination.resolve()}")


def _write(output_dir: Path, args: argparse.Namespace) -> None:
    """Render the required outputs once and pass each frame to the selected dataset writers.

    Args:
        output_dir: Directory for this run.
        args: Parsed example options.

    Raises:
        RuntimeError: A selected writer requires inputs the scene does not provide.
    """
    # Query writer requirements and combine their RenderVars so every format can use the same extracted frame.
    writers = {}
    backends = {}
    render_var_names = set()
    # Supply explicit pose-writer configs; their requirement discovery does not provide these configs.
    pose_configs = {
        "centerpose": CenterPoseWriterConfig(),
        "dope": DOPEWriterConfig(),
        "ycb_video": YCBVideoWriterConfig(class_name_to_index_map={"cube": 1, "sphere": 2}, factor_depth=1000),
    }
    for writer_name in dict.fromkeys(args.writers or WriterRegistry.list_names()):
        # Set video frame rates to the render cadence and map BOP class labels to dataset object IDs.
        options = {}
        if writer_name in ("cosmos_transfer", "lerobot"):
            options["fps"] = CAPTURE_FPS
        if writer_name == "bop":
            options["object_id_map"] = {"cube": 1, "sphere": 2}
        requirements = describe_requirements(writer_name, **options)
        config = requirements.config
        if writer_name in pose_configs:
            config = pose_configs[writer_name]
            render_var_names |= {"SemanticIdMap", "StableIdMap"}
        elif requirements.required_options or requirements.non_render_inputs or requirements.minimum_camera_views != 1:
            raise RuntimeError(f"{writer_name} needs inputs this single-camera scene does not provide.")
        writers[writer_name] = WriterRegistry.create(writer_name, config)
        backends[writer_name] = DiskBackend(DiskBackendConfig(root_dir=output_dir / writer_name))
        render_var_names |= requirements.render_vars | requirements.recommended_render_vars
        profiles = ", ".join(list_profiles(writer_name))
        print(
            f"{writer_name} (profile '{requirements.profile}' of [{profiles}]) needs {sorted(requirements.render_vars)}"
        )
    render_var_names = sorted(render_var_names)
    print(f"Rendering {render_var_names}")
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
            # Render and extract once, then pass the same frame to every writer.
            results = renderer.step(render_products={RENDER_PRODUCT_PATH}, delta_time=1.0 / CAPTURE_FPS, ordinal=1)
            frame_data = extractor.extract_all(
                results[RENDER_PRODUCT_PATH].frames[-1], var_names=render_var_names, device="cpu"
            )
            for writer_name, writer in writers.items():
                writer.write_frame(frame_id, frame_data, backends[writer_name])
            print(f"Wrote frame {frame_id} with {len(writers)} writers")

        for writer_name, writer in writers.items():
            writer.finalize(backends[writer_name])
    finally:
        # Extracted arrays borrow renderer buffers. Release them before detaching the stage.
        results = frame_data = None
        if renderer_attached:
            renderer.detach_ovstage()
        if renderer is not None:
            renderer.destroy()
        if context.stage_id != -1:
            context.close()

    for writer_name, backend in backends.items():
        print(f"{writer_name}: {len(backend.list())} files in {writer_name}/")
    print(f"Wrote {args.num_frames} frames with {len(writers)} dataset writers.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
