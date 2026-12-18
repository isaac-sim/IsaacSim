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

"""Compare a benchmark's end state with the reference that ships with the benchmark, and calibrate references.

This module has no Kit dependency, so the benchmarks and the reference update tool share one implementation.

References live next to the benchmark scripts, in ``benchmarks/references/<benchmark>/<variant>/``:
``reference.json`` holds the expected values and limits as text, and golden RGB images sit beside it. A
variant is a canonical configuration that the benchmark profile declares by name with its arguments. References
are hardware-agnostic: one reference per variant, with the same limits on every GPU model and count. GPU, CPU,
and driver are provenance only. The one documented exception is a profile's ``render_sharing_split``, which gives a
variant separate ``alone`` and ``shared`` references, by whether another render product shares the first
product's GPU, and states why in its ``note``.

References are versioned with the scripts: the references in a checkout are the references for that
checkout's benchmarks. When a change alters results, the comparison fails; if the change is intended,
regenerate the references and commit them with the change.

Expectation kinds (``KIND_LIMITS`` names their limits):

- ``position``, ``quaternion``, ``vector``: end poses and joint states; largest distance, sign-invariant
  angle, or absolute difference.
- ``scalar`` and ``count``: sensor statistics and work counts; absolute or relative error.
- ``coverage``: pixel fraction per visible prim path from instance segmentation.
- ``rgb``: golden image; 1 - SSIM and the bad-pixel fraction after area downsampling.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from pathlib import Path

import numpy as np

__all__ = [
    "SCHEMA_VERSION",
    "CONTRACT_ID",
    "DEFAULT_VARIANT",
    "REGENERATE_HINT",
    "SHARING_PARTS",
    "REFERENCE_FILE",
    "KIND_LIMITS",
    "DEFAULT_FLOORS",
    "NAMED_FLOORS",
    "CHECK_FEATURES",
    "VALIDATION_CHECKS",
    "ARTIFACT_KINDS",
    "METRIC_KINDS",
    "COVERAGE_SCOPE",
    "COVERAGE_MIN_FRACTION",
    "RANGE_QUANTILES",
    "RGB_PIXEL_TOLERANCE",
    "RGB_DOWNSAMPLE",
    "CALIBRATION_MARGIN",
    "MINIMUM_CALIBRATION_RUNS",
    "GPU_ARCHITECTURES",
    "file_sha256",
    "describe_file",
    "contained_path",
    "gpu_architecture",
    "hardware_group",
    "heading_from_quaternion",
    "return_statistics",
    "depth_statistics",
    "instance_coverage",
    "visible_instances",
    "coverage_residuals",
    "downsample_image",
    "structural_similarity",
    "floors_for",
    "extract_features",
    "compute_residuals",
    "render_sharing_part",
    "reference_name",
    "validate_reference",
    "effective_limits",
    "compare_reference",
    "report_variant",
    "calibrate",
]

SCHEMA_VERSION = 2
"""Reference file schema."""
CONTRACT_ID = "benchmark_validation_v1"
"""Identifier of the validation report contract defined by this module."""
DEFAULT_VARIANT = "default"
"""Variant name of a benchmark with one canonical configuration."""
REGENERATE_HINT = (
    "if this change is intended, regenerate references with tools/isaac/update_benchmark_references.py "
    "and commit them with the change"
)
"""How to update references, appended to failure messages."""
SHARING_PARTS = ("alone", "shared")
"""Reference parts of a variant whose profile declares a ``render_sharing_split``."""
REFERENCE_FILE = "reference.json"
"""Name of the reference file in each variant directory."""
KIND_LIMITS = {
    "position": ("distance_m",),
    "quaternion": ("angle_rad",),
    "vector": ("max_abs",),
    "scalar": ("abs_error",),
    "count": ("relative_error",),
    "coverage": ("class_set_mismatch", "max_fraction_error", "total_variation"),
    "rgb": ("ssim_error", "bad_pixel_fraction"),
}
"""Residuals bounded by each expectation kind."""
DEFAULT_FLOORS = {
    "position": {"distance_m": 1e-4},
    "quaternion": {"angle_rad": 1e-4},
    "vector": {"max_abs": 1e-4},
    "scalar": {"abs_error": 1e-3},
    "count": {"relative_error": 1e-3},
    "coverage": {"class_set_mismatch": 2.0, "max_fraction_error": 0.01, "total_variation": 0.02},
    "rgb": {"ssim_error": 0.02, "bad_pixel_fraction": 0.01},
}
"""Smallest limit per kind. Looser than the cross-hardware noise measured for ISIM-5417 (physics drift
below 5e-7 m, lidar range quantiles within 36 mm and counts within 5e-4, RGB 1 - SSIM within 0.013), so byte-identical
calibration runs never produce limits that real hardware variation exceeds."""
NAMED_FLOORS = (
    (r"_range_(q\d\d|mean)_m$", {"abs_error": 0.1}),
    (r"_depth_mean_m$", {"abs_error": 0.2}),
    (r"_fraction$", {"abs_error": 0.01}),
    (r"_valid_return_count$", {"relative_error": 2e-3}),
)
"""Floors for expectation names whose values vary more than their kind's default."""
CHECK_FEATURES = {
    "rgb_golden": r"_rgba$",
    "segmentation": r"_class_coverage$",
    "depth": r"_depth_mean_m$",
    "pointcloud": r"_range_q50_m$",
    "pointcloud_summary": r"_range_q50_m$",
    "raycast": r"^sensor_\d+_hit_count$",
    "robot_endpoints": r"(^robot_\d+_position_m|_joint_position_native)$",
    # The workload's own dataset is checked in-run against its measured frames.
    "dataset": None,
}
"""Expectation names that cover each declared validation check."""
VALIDATION_CHECKS = tuple(CHECK_FEATURES)
"""Validation checks a benchmark profile may declare."""
ARTIFACT_KINDS = (
    (r"^(robot_\d+_position_m|tool_position_m|body_position_m|recorded_positions_m)\.npy$", "position"),
    (r"^(robot_\d+_orientation_wxyz|tool_orientation_wxyz)\.npy$", "quaternion"),
    (r"^robot_\d+_joint_position_native\.npy$", "vector"),
    (r"^sensor_\d+_ranges_m\.npy$", "ranges"),
    (r"^product_\d+_class_coverage\.json$", "coverage"),
    (r"^product_\d+_rgba\.png$", "rgb"),
)
"""Report artifacts that become expectations, by file name."""
METRIC_KINDS = (
    (
        r"^(product_\d+_valid_return_count|sensor_\d+_hit_count|dataset_records"
        r"|writer_frames|dataset_frames_per_modality|recording_frame_count|measured_physics_steps|controller_steps)$",
        "count",
    ),
    (
        r"^(product_\d+_range_(q05|q25|q50|q75|mean)_m|product_\d+_depth_mean_m|product_\d+_valid_depth_fraction"
        r"|camera_\d+_distance_to_\w+_valid_fraction)$",
        "scalar",
    ),
)
"""Report metrics that become expectations, by name."""
COVERAGE_SCOPE = "instance_pixel_coverage_v1"
"""Schema identifier of per-instance pixel coverage artifacts."""
COVERAGE_MIN_FRACTION = 0.001
"""Coverage at which an instance counts as visible in a segmentation comparison."""
RANGE_QUANTILES = (0.05, 0.25, 0.5, 0.75, 0.95)
"""Range quantiles recorded for lidar, radar, and raycast returns."""
RGB_PIXEL_TOLERANCE = 16
"""8-bit per-channel difference above which a downsampled pixel counts toward ``bad_pixel_fraction``."""
RGB_DOWNSAMPLE = 4
"""Area-downsample factor applied before golden RGB comparison."""
CALIBRATION_MARGIN = 3.0
"""Factor applied to the largest calibration residual before the floor."""
MINIMUM_CALIBRATION_RUNS = 3
"""Runs needed to calibrate a reference."""
GPU_ARCHITECTURES = {"7.0": "Volta", "7.5": "Turing", "8.0": "Ampere", "8.6": "Ampere", "8.7": "Ampere"}
"""GPU architecture by CUDA compute capability; other major versions are named in ``gpu_architecture``."""
_SIGNIFICANT_DIGITS = 9


def file_sha256(path: Path) -> str:
    """Hash a file with bounded memory use.

    Args:
        path: File to hash.

    Returns:
        Hexadecimal SHA-256 digest of the complete file.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        digest = references.file_sha256(Path("validation.json"))
    """
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def describe_file(path: Path, root: Path) -> dict:
    """Return the relative path, byte count, and SHA-256 of a completed file.

    Args:
        path: Completed artifact file.
        root: Directory the artifact path is relative to.

    Returns:
        Artifact descriptor with ``path``, ``bytes``, and ``sha256``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        artifact = references.describe_file(report_dir / "robot_0_position_m.npy", report_dir)
    """
    return {"path": path.relative_to(root).as_posix(), "bytes": path.stat().st_size, "sha256": file_sha256(path)}


def contained_path(directory: Path, relative: str | Path) -> Path:
    """Join a path read from a report or reference onto its directory, refusing one that leaves it.

    Both paths are resolved, symbolic links included, so ``..`` components, absolute paths, and links
    that point elsewhere are refused.

    Args:
        directory: Directory the path must stay inside, such as a run's artifact directory.
        relative: Path relative to ``directory``, as recorded in the report or reference.

    Returns:
        The resolved path inside ``directory``.

    Raises:
        ValueError: If the path resolves outside ``directory``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        print(references.contained_path(run_dir, artifact["path"]))
    """
    base = os.path.realpath(directory)
    path = os.path.realpath(os.path.join(base, relative))
    try:
        inside = os.path.commonpath([base, path]) == base
    except ValueError:  # Paths on different Windows drives.
        inside = False
    if not inside:
        raise ValueError(f"Path {str(relative)!r} resolves outside {base}")
    return Path(path)


def gpu_architecture(compute_capability: str) -> str:
    """Name the GPU architecture of a CUDA compute capability.

    Args:
        compute_capability: ``major.minor`` as reported by ``nvidia-smi --query-gpu=compute_cap``.

    Returns:
        Architecture name, or ``sm_<major><minor>`` when unknown.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.gpu_architecture("8.9")
        'Ada'
    """
    value = str(compute_capability).strip()
    major = value.split(".", 1)[0]
    named = {"8.9": "Ada", "9": "Hopper", "10": "Blackwell", "12": "Blackwell"}
    return GPU_ARCHITECTURES.get(value) or named.get(value) or named.get(major) or "sm_" + value.replace(".", "")


def hardware_group(report: dict) -> str:
    """Group a report by the hardware that observed calibration splits depend on.

    Physics outputs split by CPU model; render outputs split by GPU architecture. GPU model
    name and count do not define groups: outputs that differ by GPU count are a defect.

    Args:
        report: Published validation report with provenance.

    Returns:
        Stable ``<cpu model> | <gpu architectures>`` label.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        group = references.hardware_group(report)  # for example "AMD EPYC 7742 | Ampere"
    """
    provenance = report.get("details", {}).get("provenance", {})
    architectures = sorted({gpu.get("architecture") or "unknown" for gpu in provenance.get("gpus", [])})
    return f"{provenance.get('cpu_model') or 'unknown'} | {'+'.join(architectures) or 'unknown'}"


def heading_from_quaternion(orientation: object) -> float:
    """Return the world yaw of a wxyz quaternion in radians, computed in float64.

    Float32 ``arctan2`` differs between CPU instruction sets, so the input is widened first.

    Args:
        orientation: Quaternion in wxyz order.

    Returns:
        Heading in radians.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> round(references.heading_from_quaternion([0.7071068, 0.0, 0.0, 0.7071068]), 6)
        1.570796
    """
    w, x, y, z = np.asarray(orientation, dtype=np.float64)
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def return_statistics(ranges: np.ndarray) -> dict:
    """Summarize valid return ranges.

    Args:
        ranges: Ranges of valid returns, in meters.

    Returns:
        Count, extrema, mean, and quantiles; zeros when there are no returns.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.return_statistics([1.0, 3.0])["range_mean_m"]
        2.0
    """
    ranges = np.asarray(ranges, dtype=np.float64)
    if not ranges.size:
        return {"valid_return_count": 0, "range_min_m": 0.0, "range_max_m": 0.0, "range_mean_m": 0.0}
    return {
        "valid_return_count": int(ranges.size),
        "range_min_m": float(ranges.min()),
        "range_max_m": float(ranges.max()),
        "range_mean_m": float(ranges.mean()),
        **{
            f"range_q{int(q * 100):02d}_m": float(value)
            for q, value in zip(RANGE_QUANTILES, np.quantile(ranges, RANGE_QUANTILES))
        },
    }


def depth_statistics(depth: np.ndarray) -> dict:
    """Summarize metric depth, where zero and positive infinity mean no return.

    Args:
        depth: HxW floating depth image in meters.

    Returns:
        Invalid (NaN or negative) count, valid count and fraction, and valid-depth extrema and mean.

    Example:

    .. code-block:: python

        >>> import numpy as np
        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.depth_statistics(np.array([[1.0, 0.0]]))["valid_depth_fraction"]
        0.5
    """
    depth = np.asarray(depth)
    valid = np.isfinite(depth) & (depth > 0)
    values = depth[valid].astype(np.float64)
    return {
        "invalid_depth_count": int(np.count_nonzero(np.isnan(depth) | (depth < 0))),
        "valid_depth_count": int(values.size),
        "valid_depth_fraction": float(valid.mean()) if depth.size else 0.0,
        "depth_min_m": float(values.min()) if values.size else 0.0,
        "depth_max_m": float(values.max()) if values.size else 0.0,
        "depth_mean_m": float(values.mean()) if values.size else 0.0,
    }


def instance_coverage(ids: np.ndarray, id_to_labels: dict) -> dict:
    """Return the fraction of pixels covered by each labeled instance.

    Renderer instance IDs can change between runs; labels (prim paths) are stable. Pixels whose
    ID has no label count as ``UNMAPPED``.

    Args:
        ids: Integer HxW (or HxWx1) instance-ID image.
        id_to_labels: Instance ID (int or string) to label.

    Returns:
        Coverage record with resolution, pixel count, and label fractions summing to one.

    Raises:
        ValueError: If the image is not a nonempty integer image.

    Example:

    .. code-block:: python

        >>> import numpy as np
        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.instance_coverage(np.array([[1, 2]]), {"1": "/World/Cube"})["classes"]
        {'/World/Cube': 0.5, 'UNMAPPED': 0.5}
    """
    ids = np.asarray(ids)
    if ids.ndim == 3 and ids.shape[-1] == 1:
        ids = ids[..., 0]
    if ids.ndim != 2 or ids.dtype.kind not in "iu" or not ids.size:
        raise ValueError(f"Expected a nonempty integer instance image, received {ids.shape} {ids.dtype}")
    labels = {int(key): str(value) for key, value in id_to_labels.items()}
    coverage: dict[str, int] = {}
    for value, count in zip(*(array.tolist() for array in np.unique(ids, return_counts=True))):
        label = labels.get(int(value), "UNMAPPED")
        coverage[label] = coverage.get(label, 0) + count
    return {
        "scope": COVERAGE_SCOPE,
        "resolution": [int(ids.shape[1]), int(ids.shape[0])],
        "pixels": int(ids.size),
        "classes": {label: count / ids.size for label, count in sorted(coverage.items())},
    }


def visible_instances(coverage: dict) -> dict[str, float]:
    """Return labeled instances, excluding unmapped and background pixels.

    Args:
        coverage: Record returned by ``instance_coverage``.

    Returns:
        Fraction per visible prim-path label.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        visible = references.visible_instances(coverage)
    """
    hidden = ("UNMAPPED", "BACKGROUND", "UNLABELLED", "INVALID")
    return {label: value for label, value in coverage["classes"].items() if label not in hidden}


def coverage_residuals(actual: dict, expected: dict, min_fraction: float) -> dict:
    """Compare per-label coverage, with hysteresis on which labels count as present.

    Args:
        actual: Observed coverage record.
        expected: Reference coverage record at the same resolution.
        min_fraction: Coverage at which a label counts as visible.

    Returns:
        Present-label mismatches, the largest per-label difference, total variation, and the labels.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        residuals = references.coverage_residuals(observed, expected, references.COVERAGE_MIN_FRACTION)
    """
    first, second = actual["classes"], expected["classes"]
    labels = set(first) | set(second)
    mismatched = sorted(
        label
        for label in labels
        if max(first.get(label, 0.0), second.get(label, 0.0)) >= min_fraction
        and min(first.get(label, 0.0), second.get(label, 0.0)) < min_fraction / 2
    )
    differences = [abs(first.get(label, 0.0) - second.get(label, 0.0)) for label in labels]
    return {
        "class_set_mismatch": len(mismatched),
        "max_fraction_error": max(differences, default=0.0),
        "total_variation": 0.5 * sum(differences),
        "mismatched_labels": mismatched,
    }


def downsample_image(image: np.ndarray, factor: int) -> np.ndarray:
    """Area-average an HxWxC image by an integer factor, cropping partial edge blocks.

    Args:
        image: Image with shape (height, width, channels).
        factor: Positive block size in pixels.

    Returns:
        Float64 image with shape (height // factor, width // factor, channels).

    Raises:
        ValueError: If the factor is invalid or larger than the image.

    Example:

    .. code-block:: python

        >>> import numpy as np
        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.downsample_image(np.ones((8, 8, 3)), 4).shape
        (2, 2, 3)
    """
    if type(factor) is not int or factor < 1:
        raise ValueError("Downsample factor must be a positive integer")
    height, width = image.shape[0] // factor, image.shape[1] // factor
    if not height or not width:
        raise ValueError("Image is smaller than the downsample factor")
    cropped = np.asarray(image, dtype=np.float64)[: height * factor, : width * factor]
    return cropped.reshape(height, factor, width, factor, -1).mean(axis=(1, 3))


def _box_mean(values: np.ndarray, window: int) -> np.ndarray:
    """Return the mean over each ``window`` x ``window`` neighborhood, for SSIM statistics."""
    integral = np.pad(values.cumsum(axis=0).cumsum(axis=1), ((1, 0), (1, 0), (0, 0)))
    total = integral[window:, window:] - integral[:-window, window:] - integral[window:, :-window]
    return (total + integral[:-window, :-window]) / (window * window)


def structural_similarity(
    first: np.ndarray, second: np.ndarray, *, data_range: float = 255.0, window: int = 7
) -> float:
    """Mean SSIM over channels with a uniform window (Wang et al. 2004 constants).

    Args:
        first: Image with shape (height, width, channels).
        second: Image with the same shape.
        data_range: Value range of the pixel data.
        window: Square window size, reduced to fit small images.

    Returns:
        Mean structural similarity; 1 means identical.

    Raises:
        ValueError: If the shapes differ or are not three-dimensional.

    Example:

    .. code-block:: python

        >>> import numpy as np
        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> image = np.random.default_rng(0).random((8, 8, 3))
        >>> references.structural_similarity(image, image)
        1.0
    """
    first, second = np.asarray(first, dtype=np.float64), np.asarray(second, dtype=np.float64)
    if first.shape != second.shape or first.ndim != 3:
        raise ValueError("SSIM requires two images with the same (height, width, channels) shape")
    window = max(1, min(window, first.shape[0], first.shape[1]))
    c1, c2 = (0.01 * data_range) ** 2, (0.03 * data_range) ** 2
    mean_a, mean_b = _box_mean(first, window), _box_mean(second, window)
    variance_a = _box_mean(first * first, window) - mean_a**2
    variance_b = _box_mean(second * second, window) - mean_b**2
    covariance = _box_mean(first * second, window) - mean_a * mean_b
    ssim = ((2 * mean_a * mean_b + c1) * (2 * covariance + c2)) / (
        (mean_a**2 + mean_b**2 + c1) * (variance_a + variance_b + c2)
    )
    return float(ssim.mean())


def _readable(value: object) -> object:
    """Round floats for stable, readable JSON; convert NumPy values to plain Python."""
    if isinstance(value, dict):
        return {key: _readable(item) for key, item in sorted(value.items())}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [_readable(item) for item in (value.tolist() if isinstance(value, np.ndarray) else value)]
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float):
        return float(f"{value:.{_SIGNIFICANT_DIGITS}g}")
    return value


def floors_for(name: str, kind: str) -> dict:
    """Return the limit floors of an expectation.

    Args:
        name: Expectation name.
        kind: Expectation kind.

    Returns:
        Floor per limit name.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.floors_for("product_0_range_q50_m", "scalar")
        {'abs_error': 0.1}
    """
    floors = dict(DEFAULT_FLOORS[kind])
    for pattern, values in NAMED_FLOORS:
        if re.search(pattern, name):
            floors.update({limit: value for limit, value in values.items() if limit in floors})
            break
    return floors


def _coverage_classes(classes: dict) -> dict:
    """Keep labels that can affect a comparison: visible, or within the visibility hysteresis."""
    return {label: value for label, value in classes.items() if value >= COVERAGE_MIN_FRACTION / 2}


def extract_features(report: dict, directory: Path) -> dict[str, tuple[str, object]]:
    """Read the values a reference compares from a published report and its artifacts.

    Args:
        report: Published validation report.
        directory: Directory holding the report's artifacts.

    Returns:
        ``(kind, value)`` per expectation name. Golden RGB values are image paths.

    Raises:
        ValueError: If an artifact path resolves outside ``directory``.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        features = references.extract_features(report, Path("run"))
    """
    checks = report["details"].get("profile_policy", {}).get("validation_checks", [])
    features: dict[str, tuple[str, object]] = {}
    for artifact in report["artifacts"]:
        path = contained_path(directory, artifact["path"])
        for pattern, kind in ARTIFACT_KINDS:
            if not re.search(pattern, path.name):
                continue
            name = path.name.split(".")[0]
            if kind == "rgb" and "rgb_golden" in checks:
                features[name] = ("rgb", path)
            elif kind == "coverage" and "segmentation" in checks:
                data = json.loads(path.read_text())
                features[name] = ("coverage", {"resolution": data["resolution"], "classes": data["classes"]})
            elif kind == "ranges":
                ranges = np.load(path, allow_pickle=False).astype(np.float64)
                ranges = ranges[np.isfinite(ranges)]
                if ranges.size:
                    # The 95th percentile can sit on a range discontinuity; it is recorded, not compared.
                    for quantile, value in zip(RANGE_QUANTILES[:-1], np.quantile(ranges, RANGE_QUANTILES[:-1])):
                        features[f"{name.removesuffix('_ranges_m')}_range_q{int(quantile * 100):02d}_m"] = (
                            "scalar",
                            float(value),
                        )
            elif kind in ("position", "quaternion", "vector"):
                features[name] = (kind, np.load(path, allow_pickle=False).astype(np.float64))
            break
    for name, value in report["metrics"].items():
        for pattern, kind in METRIC_KINDS:
            if re.search(pattern, name):
                features[name] = (kind, float(value))
                break
    return features


def _load_rgb(path: Path) -> np.ndarray:
    """Load an image file as an RGB ``uint8`` array."""
    from PIL import Image

    with Image.open(path) as image:
        array = np.asarray(image)
    if array.ndim != 3 or array.shape[-1] not in (3, 4) or array.dtype != np.uint8:
        raise ValueError(f"Expected uint8 RGB or RGBA pixels: {path.name}")
    return array


def compute_residuals(kind: str, observed: object, expected: object) -> dict:
    """Measure how far an observed value is from its expected value.

    Args:
        kind: Expectation kind.
        observed: Observed value (an image path for ``rgb``).
        expected: Expected value (an image path for ``rgb``).

    Returns:
        Residual per limit name of the kind.

    Raises:
        ValueError: If the values cannot be compared (for example, different shapes).

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.compute_residuals("count", 1001.0, 1000.0)
        {'relative_error': 0.001}
    """
    if kind == "scalar":
        return {"abs_error": abs(float(observed) - float(expected))}
    if kind == "count":
        return {"relative_error": abs(float(observed) - float(expected)) / max(abs(float(expected)), 1.0)}
    if kind == "coverage":
        if list(observed["resolution"]) != list(expected["resolution"]):
            raise ValueError("Segmentation resolution differs")
        observed = {"classes": _coverage_classes(observed["classes"])}
        residuals = coverage_residuals(observed, expected, COVERAGE_MIN_FRACTION)
        residuals.pop("mismatched_labels")
        return residuals
    if kind == "rgb":
        first, second = _load_rgb(Path(observed)), _load_rgb(Path(expected))
        if first.shape != second.shape:
            raise ValueError("Image dimensions differ")
        if first.shape[-1] == 4 and not np.array_equal(first[:, :, 3], second[:, :, 3]):
            raise ValueError("Alpha channel differs")
        factor = min(RGB_DOWNSAMPLE, *first.shape[:2])
        small_first, small_second = (downsample_image(image[:, :, :3], factor) for image in (first, second))
        bad = np.abs(small_first - small_second).max(axis=-1) > RGB_PIXEL_TOLERANCE
        return {
            "ssim_error": 1.0 - structural_similarity(small_first, small_second),
            "bad_pixel_fraction": float(np.mean(bad)),
        }
    first, second = np.asarray(observed, dtype=np.float64), np.asarray(expected, dtype=np.float64)
    if first.shape != second.shape or not first.size:
        raise ValueError(f"Array shape differs: {first.shape} vs {second.shape}")
    if not (np.isfinite(first).all() and np.isfinite(second).all()):
        raise ValueError("Array contains nonfinite values")
    if kind == "position":
        return {"distance_m": float(np.max(np.linalg.norm(first.reshape(-1, 3) - second.reshape(-1, 3), axis=1)))}
    if kind == "quaternion":
        first, second = first.reshape(-1, 4), second.reshape(-1, 4)
        first = first / np.linalg.norm(first, axis=1, keepdims=True)
        second = second / np.linalg.norm(second, axis=1, keepdims=True)
        second = second * np.where(np.sum(first * second, axis=1, keepdims=True) < 0, -1, 1)
        # Sign-invariant, and free of acos roundoff for nearly identical rotations.
        angle = 4 * np.arctan2(np.linalg.norm(first - second, axis=1), np.linalg.norm(first + second, axis=1))
        return {"angle_rad": float(np.max(angle))}
    return {"max_abs": float(np.max(np.abs(first - second)))}


def render_sharing_part(audit: dict) -> tuple[str | None, dict]:
    """Decide whether the first render product of a run rendered alone on its GPU or shared it.

    Reads the per-product device masks that the loading audit records for the benchmark's render products.
    The first expected product (camera 0) is ``shared`` when another product's mask overlaps its own. Only
    the products the benchmark declared are considered; an undeclared product (such as a viewport) is not.

    Args:
        audit: Loading audit (``loading.json``) with ``expected_render_products`` and per-product
            ``device_mask``.

    Returns:
        ``alone``, ``shared``, or None when the assignment cannot be determined, and the evidence: the
        ``device_masks`` per product and the ``decision`` or an ``error``.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> audit = {"expected_render_products": ["/a", "/b"], "products": {"/a": {"device_mask": 1}, "/b": {"device_mask": 2}}}
        >>> references.render_sharing_part(audit)[0]
        'alone'
    """
    expected = audit.get("expected_render_products") if isinstance(audit, dict) else None
    expected = expected if isinstance(expected, list) else []
    products = audit.get("products") if isinstance(audit, dict) else None
    products = products if isinstance(products, dict) else {}
    masks = {
        path: (products.get(path) if isinstance(products.get(path), dict) else {}).get("device_mask")
        for path in expected
    }
    evidence = {"device_masks": masks}
    if not masks:
        evidence["error"] = "The loading audit records no render products"
        return None, evidence
    unknown = [path for path, mask in masks.items() if type(mask) is not int or mask <= 0]
    if unknown:
        evidence["error"] = f"No device assignment recorded for {unknown}"
        return None, evidence
    first, *others = expected
    shared = any(masks[first] & masks[other] for other in others)
    evidence["decision"] = SHARING_PARTS[shared]
    return SHARING_PARTS[shared], evidence


def reference_name(variant: str, part: str | None = None) -> str:
    """Name the reference of a canonical variant, or of one part of a run that validates several times.

    Args:
        variant: Canonical variant name from the benchmark profile.
        part: Part of the run, such as ``population_1``; None for a run that validates once.

    Returns:
        Directory name of the reference under its benchmark.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.reference_name("rotary"), references.reference_name("default", "population_1")
        ('rotary', 'population_1')
    """
    if not part:
        return variant
    return part if variant == DEFAULT_VARIANT else f"{variant}_{part}"


def validate_reference(reference: dict) -> None:
    """Reject malformed references and invalid limits.

    Args:
        reference: Parsed ``reference.json``.

    Raises:
        ValueError: If the reference is invalid.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        references.validate_reference(json.loads(Path("reference.json").read_text()))
    """
    if not isinstance(reference, dict) or reference.get("schema_version") != SCHEMA_VERSION:
        raise ValueError("Unsupported reference schema")
    for field in ("benchmark_id", "variant"):
        if not isinstance(reference.get(field), str) or not reference[field]:
            raise ValueError(f"Reference requires {field}")
    if not isinstance(reference.get("note", ""), str):
        raise ValueError("A reference note must be text")
    expectations = reference.get("expectations")
    if not isinstance(expectations, dict):
        raise ValueError("Reference expectations must be an object")
    for name, expectation in expectations.items():
        if not isinstance(expectation, dict) or expectation.get("kind") not in KIND_LIMITS:
            raise ValueError(f"Unsupported expectation: {name}")
        limits = expectation.get("limits")
        if not isinstance(limits, dict) or set(limits) != set(KIND_LIMITS[expectation["kind"]]):
            raise ValueError(f"Expectation {name} requires limits {KIND_LIMITS[expectation['kind']]}")
        for limit, value in limits.items():
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f"Expectation {name} has an invalid {limit} limit: {value}")
        if "expected" not in expectation:
            raise ValueError(f"Expectation {name} has no expected value")


def effective_limits(name: str, expectation: dict) -> dict:
    """Return an expectation's limits, raised to the current floors.

    Floors only loosen limits, so raising a floor never requires regenerating references.

    Args:
        name: Expectation name.
        expectation: Expectation with ``kind`` and ``limits``.

    Returns:
        Limit per residual.

    Example:

    .. code-block:: python

        >>> from isaacsim.benchmark.services import validation_references as references
        >>>
        >>> references.effective_limits("robot_0_position_m", {"kind": "position", "limits": {"distance_m": 0.0}})
        {'distance_m': 0.0001}
    """
    floors = floors_for(name, expectation["kind"])
    return {limit: max(float(value), floors[limit]) for limit, value in expectation["limits"].items()}


def compare_reference(report: dict, observed_root: Path, reference_root: Path | None, *, name: str | None) -> dict:
    """Compare a report with the shipped reference of its canonical variant.

    For a canonical variant, status 1 means every expectation passed and 0 means validation failed: a
    value outside its limit, or a missing or invalid reference. A custom configuration (``name`` None) has
    status -1, "configuration not referenced", and does not fail.

    Args:
        report: Published validation report.
        observed_root: Directory holding the report's artifacts.
        reference_root: Reference root, holding one directory per benchmark.
        name: Reference name (``reference_name``) of the run's canonical variant; None for a custom
            configuration.

    Returns:
        ``status``, ``reason``, ``comparisons``, ``variant``, and the reference file used.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        result = references.compare_reference(report, run_dir, root, name="rotary")
    """
    benchmark = report["benchmark_id"]
    result = {"status": 0, "reason": "", "comparisons": [], "variant": name}
    if name is None:
        result.update(status=-1, reason="Configuration not referenced: the arguments are not a canonical variant")
        return result
    try:
        path = (
            contained_path(reference_root, Path(benchmark, name, REFERENCE_FILE))
            if reference_root is not None
            else None
        )
    except (TypeError, ValueError) as error:
        result["reason"] = f"Invalid reference name {benchmark}/{name}: {error}"
        return result
    if path is None or not path.is_file():
        result["reason"] = (
            f"No reference for {benchmark}/{name}; generate it with tools/isaac/update_benchmark_references.py "
            "and commit it"
        )
        return result
    result["reference"] = str(path)
    try:
        reference = json.loads(path.read_text())
        validate_reference(reference)
        if (reference["benchmark_id"], reference["variant"]) != (benchmark, name):
            raise ValueError(f"it describes {reference['benchmark_id']}/{reference['variant']}")
    except Exception as error:  # noqa: BLE001
        result["reason"] = f"Invalid reference {path}: {error}"
        return result
    try:
        features = extract_features(report, Path(observed_root))
    except Exception as error:  # noqa: BLE001
        result["reason"] = f"Cannot read the run's values: {type(error).__name__}: {error}"
        return result
    for expectation_name, expectation in sorted(reference["expectations"].items()):
        comparison = {"name": f"reference_{expectation_name}", "status": 0, "reason": ""}
        kind = expectation["kind"]
        if expectation_name not in features:
            comparison["reason"] = "The run did not record this value"
        elif features[expectation_name][0] != kind:
            comparison["reason"] = (
                f"The run recorded a {features[expectation_name][0]} value, the reference expects {kind}"
            )
        else:
            try:
                expected = (
                    contained_path(path.parent, expectation["expected"]) if kind == "rgb" else expectation["expected"]
                )
                residuals = compute_residuals(kind, features[expectation_name][1], expected)
                limits = effective_limits(expectation_name, expectation)
                comparison["residuals"] = residuals
                failed = {limit: value for limit, value in residuals.items() if value > limits[limit]}
                comparison["status"] = int(not failed)
                if failed:
                    comparison["reason"] = f"Beyond limits {limits}: {failed}"
            except Exception as error:  # noqa: BLE001
                comparison["reason"] = f"{type(error).__name__}: {error}"
        result["comparisons"].append(comparison)
    result["status"] = int(all(item["status"] == 1 for item in result["comparisons"]))
    if not result["status"]:
        result["reason"] = f"Results differ from the shipped reference for {benchmark}/{name}; {REGENERATE_HINT}"
    return result


def report_variant(report: dict) -> str | None:
    """Return the reference name a validation report was compared under, or None for a custom run.

    Args:
        report: Published validation report.

    Returns:
        The ``reference_name`` recorded by the run, or None.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        name = references.report_variant(json.loads(Path("validation.json").read_text()))
    """
    return report.get("details", {}).get("reference", {}).get("variant")


def _median(kind: str, values: list) -> object:
    """Return the per-element median of calibration values; quaternions are sign-aligned first, coverage per class."""
    if kind == "quaternion":
        first = np.asarray(values[0]).reshape(-1, 4)
        aligned = []
        for value in values:
            value = np.asarray(value).reshape(-1, 4)
            aligned.append(value * np.where(np.sum(first * value, axis=1, keepdims=True) < 0, -1, 1))
        median = np.median(aligned, axis=0)
        return (median / np.linalg.norm(median, axis=1, keepdims=True)).reshape(np.asarray(values[0]).shape)
    if kind == "coverage":
        labels = sorted({label for value in values for label in value["classes"]})
        classes = {label: float(np.median([value["classes"].get(label, 0.0) for value in values])) for label in labels}
        return {"resolution": list(values[0]["resolution"]), "classes": _coverage_classes(classes)}
    return np.median(np.asarray(values, dtype=np.float64), axis=0)


def _gpu_count_discrepancy(name: str, kind: str, values: list, counts: list, floors: dict) -> dict | None:
    """Report an expectation whose runs differ by GPU count more than they vary within one GPU count."""
    by_count: dict = {}
    for value, count in zip(values, counts):
        by_count.setdefault(count, []).append(value)
    if len(by_count) < 2:
        return None
    centers = {}
    within = dict.fromkeys(KIND_LIMITS[kind], 0.0)
    for count, items in by_count.items():
        if kind == "rgb":
            spread = [max(compute_residuals("rgb", item, other)["ssim_error"] for other in items) for item in items]
            centers[count] = items[int(np.argmin(spread))]
        else:
            centers[count] = _median(kind, items)
        for item in items:
            for limit, value in compute_residuals(kind, item, centers[count]).items():
                within[limit] = max(within[limit], value)
    ordered = sorted(centers, key=str)
    between = dict.fromkeys(KIND_LIMITS[kind], 0.0)
    for index, first in enumerate(ordered):
        for second in ordered[index + 1 :]:
            for limit, value in compute_residuals(kind, centers[first], centers[second]).items():
                between[limit] = max(between[limit], value)
    flagged = {limit: value for limit, value in between.items() if value > floors[limit] and value > 2 * within[limit]}
    if not flagged:
        return None
    return {"expectation": name, "between_gpu_counts": _readable(between), "within_gpu_count": _readable(within)}


def calibrate(runs: list[tuple[dict, Path]], *, margin: float = CALIBRATION_MARGIN) -> dict:
    """Derive a reference from several runs of one canonical variant.

    Each expected value is the median over runs; the golden image is the run whose image is closest to the
    others. Each limit is ``margin`` times the largest residual of any run, and never below its floor.
    Residuals are summarized per hardware group (CPU model and GPU architecture) and per GPU count, and a
    difference between the GPU counts' typical values that exceeds the floor and twice the spread within
    a GPU count is reported: outputs that depend on the GPU count are a defect, not something to calibrate
    around.

    Args:
        runs: ``(report, artifact directory)`` of at least ``MINIMUM_CALIBRATION_RUNS`` runs.
        margin: Factor applied to the largest residual.

    Returns:
        ``reference`` (the file content), ``images`` (expectation name to source image path), ``groups``
        (largest residual per hardware group), ``gpu_count_discrepancies``, and ``runs`` (provenance of
        each run, for the commit message).

    Raises:
        ValueError: If there are too few runs or they belong to different variants.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services import validation_references as references

        result = references.calibrate([(report, run_dir) for report, run_dir in runs])
    """
    if len(runs) < MINIMUM_CALIBRATION_RUNS:
        raise ValueError(f"Calibration needs at least {MINIMUM_CALIBRATION_RUNS} runs, received {len(runs)}")
    if not (math.isfinite(margin) and margin >= 1):
        raise ValueError("The calibration margin must be at least 1")
    identities = {(report["benchmark_id"], report_variant(report)) for report, _ in runs}
    if len(identities) != 1 or None in next(iter(identities)):
        raise ValueError(f"Calibration runs must share one canonical variant, received {sorted(map(str, identities))}")
    benchmark, variant = identities.pop()
    features = [extract_features(report, directory) for report, directory in runs]
    names = sorted(set.intersection(*(set(item) for item in features)))
    labels = [
        (hardware_group(report), report["details"].get("execution_mode", {}).get("/renderer/multiGpu/currentGpuCount"))
        for report, _ in runs
    ]
    expectations, images, groups, discrepancies = {}, {}, {}, []
    for name in names:
        kind = features[0][name][0]
        values = [item[name][1] for item in features]
        if kind == "rgb":
            # The medoid image: smallest largest SSIM residual against the other runs.
            spread = [max(compute_residuals("rgb", value, other)["ssim_error"] for other in values) for value in values]
            expected = values[int(np.argmin(spread))]
            images[name] = Path(expected)
        else:
            expected = _median(kind, values)
        residuals = [compute_residuals(kind, value, expected) for value in values]
        floors = floors_for(name, kind)
        limits = {
            limit: max(floors[limit], margin * max(item[limit] for item in residuals)) for limit in KIND_LIMITS[kind]
        }
        expectations[name] = {
            "kind": kind,
            "expected": f"{name}.png" if kind == "rgb" else _readable(expected),
            "limits": _readable(limits),
        }
        for (group, _), item in zip(labels, residuals):
            for limit, value in item.items():
                groups.setdefault(name, {}).setdefault(limit, {}).setdefault(group, 0.0)
                groups[name][limit][group] = max(groups[name][limit][group], value)
        discrepancy = _gpu_count_discrepancy(name, kind, values, [count for _, count in labels], floors)
        if discrepancy:
            discrepancies.append(discrepancy)
    reference = {
        "schema_version": SCHEMA_VERSION,
        "benchmark_id": benchmark,
        "variant": variant,
        "expectations": expectations,
    }
    provenance = [
        {
            "run_id": report["run_id"],
            "pipeline": report["details"].get("provenance", {}).get("ci", {}).get("CI_PIPELINE_ID"),
            "job": report["details"].get("provenance", {}).get("ci", {}).get("CI_JOB_ID"),
            "host": report["details"].get("provenance", {}).get("host"),
            "hardware_group": group,
            "gpu_count": count,
        }
        for (report, _), (group, count) in zip(runs, labels)
    ]
    return {
        "reference": reference,
        "images": images,
        "groups": groups,
        "gpu_count_discrepancies": discrepancies,
        "runs": provenance,
    }
