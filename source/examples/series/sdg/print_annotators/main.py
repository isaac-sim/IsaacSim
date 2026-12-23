# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Print image dimensions, pixel ranges, bounding-box fields, and ID maps from a labelled scene.

Use the printed arrays and records to inspect the data returned by ovannotators before saving a dataset.
"""

from __future__ import annotations

import argparse
from typing import Any

import numpy as np
import ovrtx
from isaacsim.client.prims import Camera
from isaacsim.client.prims.lights import DomeLight
from isaacsim.client.prims.render import RenderProduct
from isaacsim.client.prims.shapes import Cube, Sphere
from isaacsim.client.stage import Stage
from isaacsim.client.utils.semantics import add_labels
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.usd.ovstage import borrow_stage
from ovannotators import OvrtxOutput
from pxr import Gf

ANNOTATOR_RENDER_VARS = {
    "rgb": "LdrColor",
    "hdr": "HdrColor",
    "distance_to_camera": "DistanceToCameraSD",
    "distance_to_image_plane": "DistanceToImagePlaneSD",
    "normals": "NormalSD",
    "motion_vectors": "TargetMotionSD",
    "camera_position": "Camera3dPositionSD",
    "diffuse_albedo": "DiffuseAlbedoSD",
    "semantic_segmentation": "SemanticSegmentation",
    "instance_segmentation": "SemanticInstanceSegmentation",
    "instance_id_segmentation": "StableIdSegmentation",
    "bounding_box_2d_tight": "SemanticBoundingBox2DTight",
    "bounding_box_2d_loose": "SemanticBoundingBox2DLoose",
    "bounding_box_3d": "SemanticBoundingBox3D",
    "camera_params": "CameraParams",
    "semantic_id_map": "SemanticIdMap",
    "stable_id_map": "StableIdMap",
}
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


def _print_output(annotator_name: str, render_var_name: str, value: Any) -> None:
    """Print array dimensions and value ranges, structured-array fields and a record, or ID-map entries.

    Args:
        annotator_name: Replicator annotator name.
        render_var_name: Renderer output source name.
        value: Extracted image array, structured array, or ID map.
    """
    print(f"\n{annotator_name} -> {render_var_name}")
    if isinstance(value, dict):
        # ID maps translate the integer IDs in segmentation images and box records to labels or prim paths.
        print(f"  dict with {len(value)} entries: {value}")
        return
    array = value.numpy() if hasattr(value, "numpy") else value
    if array.dtype.names:
        # Bounding boxes and camera parameters are NumPy structured arrays.
        print(f"  {len(array)} records with fields {array.dtype.names}")
        print(f"  first record: {array[0] if len(array) else None}")
        return
    print(f"  {type(value).__name__} on {getattr(value, 'device', 'cpu')}: shape {array.shape}, {array.dtype}")
    finite = array[np.isfinite(array)] if array.dtype.kind == "f" else array
    if finite.size:
        print(f"  value range: {finite.min()} to {finite.max()}")
    else:
        print("  No finite values.")


def main() -> None:
    """Render one frame and print image dimensions, value ranges, annotation fields, and ID maps."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--annotators",
        nargs="+",
        choices=list(ANNOTATOR_RENDER_VARS),
        default=list(ANNOTATOR_RENDER_VARS),
        help="Replicator annotator names to print.",
    )
    args = parser.parse_args()
    render_var_names = [ANNOTATOR_RENDER_VARS[name] for name in args.annotators]

    context = make_local_context()
    renderer = None
    renderer_attached = False
    results = frame = frame_data = None
    try:
        _author_scene(context, render_var_names)
        context.finalize()
        renderer = ovrtx.Renderer()
        # The context owns the stage. The renderer gets a view that never destroys it.
        renderer.attach_ovstage(borrow_stage(context.stage_pointer))
        renderer_attached = True
        results = renderer.step(render_products={RENDER_PRODUCT_PATH}, delta_time=1.0 / 60.0, ordinal=1)
        frame = results[RENDER_PRODUCT_PATH].frames[-1]

        extractor = OvrtxOutput()
        print(f"Available render vars: {extractor.available_vars(frame)}")
        # Images become host Warp arrays; boxes, camera parameters, and ID maps are decoded on the CPU.
        frame_data = extractor.extract_all(frame, var_names=render_var_names, device="cpu")
        print(f"Frame captured from {frame.start_time:.3f} s to {frame.end_time:.3f} s")
        for annotator_name in args.annotators:
            render_var_name = ANNOTATOR_RENDER_VARS[annotator_name]
            _print_output(annotator_name, render_var_name, frame_data[render_var_name])
        print(f"\nPrinted {len(args.annotators)} annotators.")
    finally:
        # Extracted arrays borrow renderer buffers. Release them before detaching the stage.
        results = frame = frame_data = None
        if renderer_attached:
            renderer.detach_ovstage()
        if renderer is not None:
            renderer.destroy()
        if context.stage_id != -1:
            context.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
