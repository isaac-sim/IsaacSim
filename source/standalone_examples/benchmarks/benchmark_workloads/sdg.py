# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Check the datasets that SDG workloads wrote during measurement."""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np

BASIC_WRITER_FILES = {
    "rgb": (("rgb", "png"),),
    "distance_to_camera": (("distance_to_camera", "npy"),),
    "distance_to_image_plane": (("distance_to_image_plane", "npy"),),
    "normals": (("normals", "png"),),
    "motion_vectors": (("motion_vectors", "npy"),),
    "camera_params": (("camera_params", "json"),),
    "skeleton_data": (("skeleton", "json"),),
    "semantic_segmentation": (("semantic_segmentation", "png"), ("semantic_segmentation_labels", "json")),
    "instance_id_segmentation": (("instance_id_segmentation", "png"), ("instance_id_segmentation_mapping", "json")),
    "instance_segmentation": (
        ("instance_segmentation", "png"),
        ("instance_segmentation_mapping", "json"),
        ("instance_segmentation_semantics_mapping", "json"),
    ),
    "occlusion": (("occlusion", "npy"),),
    "pointcloud": tuple(
        (name, "npy")
        for name in ("pointcloud", "pointcloud_instance", "pointcloud_normals", "pointcloud_rgb", "pointcloud_semantic")
    ),
    **{
        kind: ((kind, "npy"), (kind + "_labels", "json"), (kind + "_prim_paths", "json"))
        for kind in ("bounding_box_2d_tight", "bounding_box_2d_loose", "bounding_box_3d")
    },
}
"""Files that ``BasicWriter`` writes per frame for each annotator."""
COSMOS_MODALITIES = ("rgb", "depth", "segmentation", "shaded_seg", "edges")
"""Image sequences that ``CosmosWriter`` writes per frame."""


def _read_image(path: Path) -> np.ndarray:
    """Read an image file into an array."""
    from PIL import Image

    with Image.open(path) as image:
        return np.asarray(image).copy()


def check_writer_frames(report: Any, delivered: int, expected: int) -> None:
    """Check that the workload's writer received one callback per measured frame.

    Args:
        report: Validation report.
        delivered: Writer callbacks during measurement.
        expected: Measured frames.

    Example:

    .. code-block:: python

        from benchmark_workloads import sdg

        sdg.check_writer_frames(report, writer.callbacks - callbacks_at_start, num_frames)
    """
    report.metrics["writer_frames"] = delivered
    report.check("writer_frames", delivered == expected > 0, f"{delivered} writer frames for {expected} measured")


def check_basic_writer_dataset(
    report: Any, directory: Path, num_frames: int, num_cameras: int, annotators: Sequence[str]
) -> None:
    """Check that ``BasicWriter`` wrote every measured frame of every annotator and camera.

    The final frame of each camera must also have a visible RGB image and valid distance values.

    Args:
        report: Validation report.
        directory: Writer output directory, after writing completed.
        num_frames: Measured frames, numbered from zero.
        num_cameras: Render products attached to the writer.
        annotators: Enabled annotators; ``_fast`` suffixes are ignored.

    Example:

    .. code-block:: python

        from benchmark_workloads import sdg

        sdg.check_basic_writer_dataset(report, output_directory, num_frames, 2, ["rgb", "distance_to_camera"])
    """
    directory = Path(directory)
    kinds = sorted({name.removesuffix("_fast") for name in annotators})
    unknown = sorted(set(kinds) - set(BASIC_WRITER_FILES))
    if unknown:
        raise ValueError(f"Unsupported BasicWriter annotators: {unknown}")

    def record(camera: int, kind: str, base: str, extension: str, frame: int) -> Path:
        """Return the path, relative to the dataset root, of one file the writer must have written."""
        folder = Path(f"rp_{camera}") / kind if num_cameras > 1 else Path()
        return folder / f"{base}_{frame:04}.{extension}"

    expected = {
        record(camera, kind, base, extension, frame).as_posix()
        for camera in range(num_cameras)
        for kind in kinds
        for base, extension in BASIC_WRITER_FILES[kind]
        for frame in range(num_frames)
    }
    actual = {
        path.relative_to(directory).as_posix()
        for path in directory.rglob("*")
        if path.is_file() and path.name != "metadata.txt"
    }
    missing, extra = sorted(expected - actual), sorted(actual - expected)
    report.metrics.update(
        dataset_records=len(actual), dataset_missing_records=len(missing), dataset_extra_records=len(extra)
    )
    report.check(
        "dataset_frames", bool(expected) and not missing and not extra, f"Missing {missing[:10]}; extra {extra[:10]}"
    )
    if missing:
        return
    for camera in range(num_cameras):
        if "rgb" in kinds:
            rgb = _read_image(directory / record(camera, "rgb", "rgb", "png", num_frames - 1))[:, :, :3]
            report.metrics[f"camera_{camera}_rgb_stdev"] = float(rgb.std())
            report.check(f"camera_{camera}_rgb_visible", bool(rgb.std() > 0), "The last RGB frame is uniform")
        for kind in ("distance_to_camera", "distance_to_image_plane"):
            if kind not in kinds:
                continue
            depth = np.load(directory / record(camera, kind, kind, "npy", num_frames - 1), allow_pickle=False)
            valid = np.isfinite(depth) & (depth > 0)
            report.metrics[f"camera_{camera}_{kind}_valid_fraction"] = float(valid.mean())
            report.metrics[f"camera_{camera}_{kind}_mean_m"] = float(depth[valid].mean()) if valid.any() else 0.0
            report.check(
                f"camera_{camera}_{kind}_values",
                bool(valid.any()) and not bool(np.isnan(depth).any() or (depth < 0).any()),
                "The last depth frame has no valid return, NaN, or negative values",
            )


def check_cosmos_dataset(report: Any, directory: Path, num_frames: int, segmentation_mapping: dict) -> None:
    """Check that ``CosmosWriter`` wrote every measured frame of each modality and that the scene is in view.

    ``CosmosWriter`` also writes one frame when measurement starts, before the first measured step,
    so each modality must hold exactly ``num_frames + 1`` contiguous images numbered from zero. The
    observed count is recorded as ``dataset_frames_per_modality``.

    Args:
        report: Validation report.
        directory: Writer output directory, after writing completed.
        num_frames: Measured frames.
        segmentation_mapping: Class name to RGBA color used by the segmentation modality.

    Example:

    .. code-block:: python

        from benchmark_workloads import sdg

        sdg.check_cosmos_dataset(report, output_directory, num_frames, {"cube": [255, 0, 0, 255]})
    """
    clip = Path(directory) / "clip_0000"
    counts = {kind: len(list((clip / kind).glob(f"{kind}_*.png"))) for kind in COSMOS_MODALITIES}
    frames = num_frames + 1  # the measured steps plus the frame written when measurement starts
    expected = {f"{kind}_{frame:04}.png" for kind in COSMOS_MODALITIES for frame in range(frames)}
    actual = {path.name for kind in COSMOS_MODALITIES for path in (clip / kind).glob("*.png")}
    report.metrics["dataset_frames_per_modality"] = min(counts.values())
    report.check(
        "dataset_frames",
        num_frames > 0 and actual == expected,
        f"Expected {frames} frames per modality for {num_frames} measured frames, found {counts}",
    )
    if actual != expected:
        return
    last = f"{frames - 1:04}"
    rgb = _read_image(clip / "rgb" / f"rgb_{last}.png")[:, :, :3]
    report.check("rgb_geometry_visible", bool(rgb.std() > 0), "The last RGB frame is uniform")
    segmentation = _read_image(clip / "segmentation" / f"segmentation_{last}.png").reshape(-1, 4)
    colors = np.asarray(list(segmentation_mapping.values()), dtype=segmentation.dtype)
    covered = {
        name: float(np.mean(np.all(segmentation == color, axis=1))) for name, color in zip(segmentation_mapping, colors)
    }
    report.metrics.update({f"segmentation_{name}_fraction": value for name, value in covered.items()})
    report.check(
        "segmentation_geometry_visible", any(value > 0 for value in covered.values()), "No mapped class is in view"
    )


def read_body_positions(bodies: Any) -> tuple[np.ndarray, np.ndarray]:
    """Read rigid-body positions from PhysX and as rendered (Fabric or USD), without stepping.

    Args:
        bodies: ``isaacsim.core.experimental.prims.RigidPrim`` view of the simulated bodies.

    Returns:
        PhysX positions and rendered positions, both Nx3 in meters.

    Example:

    .. code-block:: python

        from benchmark_workloads import sdg

        physics, rendered = sdg.read_body_positions(bodies)
    """
    import omni.replicator.core as rep

    positions = bodies.get_world_poses()[0].numpy().astype(np.float64)
    rendered = np.asarray(
        [list(rep.functional.utils.get_world_transform(path).GetTranslation()) for path in bodies.paths],
        dtype=np.float64,
    )
    return positions, rendered


def check_body_motion(report: Any, positions: Any, start_positions: Any, rendered_positions: Any | None = None) -> None:
    """Check that rigid bodies moved during measurement and that rendering shows their PhysX poses.

    Saves the final body positions for reference comparison.

    Args:
        report: Validation report.
        positions: Final PhysX body positions, Nx3 in meters.
        start_positions: Body positions the measurement started from (or last commanded), Nx3.
        rendered_positions: Final rendered body positions, Nx3; None skips the render check, for
            workloads whose randomizer rewrites rendered poses after the last physics step.

    Example:

    .. code-block:: python

        from benchmark_workloads import sdg

        positions, rendered = sdg.read_body_positions(bodies)
        sdg.check_body_motion(report, positions, start_positions, rendered)
    """
    positions = np.asarray(positions, dtype=np.float64)
    report.save_array("body_position_m", positions)
    displacement = np.linalg.norm(positions - np.asarray(start_positions, dtype=np.float64), axis=1)
    report.metrics["body_displacement_max_m"] = float(displacement.max()) if displacement.size else 0.0
    report.check(
        "bodies_moved",
        bool(displacement.size and np.isfinite(displacement).all() and displacement.max() > 0),
        "No body moved during measurement",
    )
    if rendered_positions is None:
        return
    errors = np.linalg.norm(np.asarray(rendered_positions, dtype=np.float64) - positions, axis=1)
    error = float(errors.max()) if errors.size else 0.0
    report.metrics["render_physics_position_error_max_m"] = error
    report.check("render_matches_physics", error <= 1e-3, f"Rendered body poses differ from PhysX by {error} m")


def check_written_frames(report: Any, name: str, directory: Path, pattern: str) -> None:
    """Check that a writer whose frame count the workload does not fix wrote at least one frame.

    Args:
        report: Validation report.
        name: Writer name used in the check and metric.
        directory: Writer output directory, after writing completed.
        pattern: Glob of one frame's file, relative to ``directory``.

    Example:

    .. code-block:: python

        from benchmark_workloads import sdg

        sdg.check_written_frames(report, "rgb", output_directory, "rgb_*.png")
    """
    files = sorted(Path(directory).glob(pattern))
    report.metrics[f"{name}_frames"] = len(files)
    report.check(f"{name}_frames_written", bool(files), f"No {pattern} under {directory}")
