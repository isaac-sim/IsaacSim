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

"""Shared asset composition, serialization, and frame helpers for asset bringup.

Rotation order and quaternion adapters follow the controller API. These helpers
retain the metre-stage divergence threshold used by the bringup measurements.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp
from pxr import Sdf, Usd, UsdGeom

from .controllers._utils import rotation_matrix_to_intrinsic_xyz_degrees, rotation_offset_quat_xyzw

_DIVERGENCE_BOUND = 1.0e3


def _unit(vector: Sequence[float]) -> np.ndarray:
    """Normalize a vector, returning it unchanged when degenerate.

    Args:
        vector: Vector to normalize.

    Returns:
        Unit vector, or the input when its norm is negligible.
    """
    values = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(values))
    return values / norm if norm > 1e-9 else values


def _angle_between_degrees(first: Sequence[float], second: Sequence[float]) -> float:
    """Return the unsigned angle between two directions, in degrees.

    Args:
        first: First direction.
        second: Second direction.

    Returns:
        Angle in degrees, or ``nan`` when either direction is degenerate.
    """
    left, right = _unit(first), _unit(second)
    if float(np.linalg.norm(left)) < 0.5 or float(np.linalg.norm(right)) < 0.5:
        return float("nan")
    return float(np.degrees(np.arccos(np.clip(float(np.dot(left, right)), -1.0, 1.0))))


def _principal_axis(vector: Sequence[float]) -> tuple[np.ndarray, str, float]:
    """Name the signed principal axis a direction points along.

    Args:
        vector: Direction to label.

    Returns:
        Unit axis vector, its label such as ``+Y``, and how far in degrees the
        input sits from it.
    """
    values = _unit(vector)
    if float(np.linalg.norm(values)) < 0.5:
        return np.zeros(3, dtype=np.float64), "?", float("nan")
    index = int(np.argmax(np.abs(values)))
    axis = np.zeros(3, dtype=np.float64)
    axis[index] = 1.0 if values[index] >= 0.0 else -1.0
    label = f"{'+' if values[index] >= 0.0 else '-'}{'XYZ'[index]}"
    return axis, label, _angle_between_degrees(values, axis)


def _axis_angle_matrix(axis: Sequence[float], angle_radians: float) -> np.ndarray:
    """Return the rotation matrix for an angle about an arbitrary axis.

    Args:
        axis: Rotation axis.
        angle_radians: Rotation angle in radians.

    Returns:
        Rotation matrix.
    """
    return transform_utils.rotation_vector_to_matrix(_unit(axis) * angle_radians, device="cpu").numpy()


def _matrix_to_intrinsic_xyz_degrees(matrix: np.ndarray) -> tuple[float, float, float]:
    """Decompose a rotation into the intrinsic X, Y, Z degrees a definition stores.

    A definition's ``rotation_offset_degrees`` is composed as ``Rx @ Ry @ Rz``, so
    the decomposition has to match that order exactly or the emitted triple will
    not reproduce the rotation it was derived from.

    Args:
        matrix: Rotation matrix to decompose.

    Returns:
        Intrinsic X, Y, and Z angles in degrees.
    """
    return tuple(round(value, 4) for value in rotation_matrix_to_intrinsic_xyz_degrees(matrix))


def _clean_angle(value: float) -> float:
    """Round a derived angle, snapping a near-multiple of 90 onto it.

    A half turn is the same rotation either way round, so -180 is emitted as +180
    to match the shipped definitions rather than as an equivalent that reads as a
    different value.

    Args:
        value: Angle in degrees.

    Returns:
        The tidied angle.
    """
    value = float(value)
    nearest_quarter_turn = round(value / 90.0) * 90.0
    if abs(value - nearest_quarter_turn) < 0.5:
        return 180.0 if nearest_quarter_turn == -180.0 else float(nearest_quarter_turn)
    return float(round(value, 2))


def _rotation_offset_matrix(degrees: Sequence[float]) -> np.ndarray:
    """Return the rotation a definition's ``rotation_offset_degrees`` composes to.

    The matrix is built through the same helper the floating controller uses, so a
    round trip through it checks the emitted triple against the runtime rather
    than against this module's own convention.

    Args:
        degrees: Intrinsic X, Y, and Z angles in degrees.

    Returns:
        Rotation matrix.
    """
    x, y, z, w = rotation_offset_quat_xyzw(*(float(value) for value in degrees))
    # The controller uses `xyzw`; the shared transform API expects `wxyz`.
    return transform_utils.quaternion_to_rotation_matrix((w, x, y, z), dtype=wp.float64, device="cpu").numpy()


def _compose_asset_stage(asset_uri: str, *, root_path: str) -> Usd.Stage:
    """Reference an asset onto a throwaway in-memory stage.

    Composing the asset rather than reading whatever is open is what lets every
    structural fact be established before anything is loaded, and it leaves the
    caller's stage neither read nor modified.

    Args:
        asset_uri: Resolved asset location.
        root_path: Prim the asset is referenced onto, so a survey reports paths
            named after the type of asset being surveyed.

    Returns:
        A stage carrying the asset under the survey root, with the asset's own
        stage metrics copied across so a millimetre-authored articulation keeps
        its scale.

    Raises:
        RuntimeError: If the asset cannot be opened as a USD layer or cannot be
            referenced. Neither is a finding about the gripper.
    """
    if Sdf.Layer.FindOrOpen(asset_uri) is None:
        raise RuntimeError(f"'{asset_uri}' resolved but could not be opened as a USD layer")
    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim(root_path, "Xform")
    if not prim.GetReferences().AddReference(Sdf.Reference(asset_uri)):
        raise RuntimeError(f"Could not reference '{asset_uri}' while surveying it")
    stage.SetDefaultPrim(prim)
    _copy_stage_metrics(asset_uri, stage)
    return stage


def _rotation_angle_degrees(first: np.ndarray, second: np.ndarray) -> float:
    """Return the geodesic angle between two rotation matrices, in degrees.

    Args:
        first: First rotation.
        second: Second rotation.

    Returns:
        Angle in degrees.
    """
    angle = transform_utils.rotation_matrix_distance(first, second, dtype=wp.float64, device="cpu").numpy()[0]
    return float(np.degrees(angle))


def _is_diverged(*values: float) -> bool:
    """Return whether any reading has left the metre scale or gone non-finite.

    Args:
        *values: Readings to test.

    Returns:
        True when a reading is not finite or sits past the divergence bound.
    """
    return any(not math.isfinite(float(value)) or abs(float(value)) > _DIVERGENCE_BOUND for value in values)


def _copy_stage_metrics(asset_uri: str, stage: Usd.Stage) -> None:
    """Carry a referenced asset's linear units and up axis onto an overlay stage.

    A reference does not convert units, so the overlay has to declare the same
    metrics as the asset it wraps for the units check on the next reference to
    reach the same verdict, and for the overlay to open standalone at the right
    scale. The values are read from the asset's root layer, which is where a
    single-file vendor asset declares them.
    """
    layer = Sdf.Layer.FindOrOpen(asset_uri)
    if layer is None:
        return
    metrics = layer.pseudoRoot
    if metrics.HasInfo("metersPerUnit"):
        UsdGeom.SetStageMetersPerUnit(stage, float(metrics.GetInfo("metersPerUnit")))
    if metrics.HasInfo("upAxis"):
        UsdGeom.SetStageUpAxis(stage, str(metrics.GetInfo("upAxis")))


def to_yaml_types(value: Any) -> Any:
    """Convert a normalized specification into types the YAML dumper accepts."""
    if isinstance(value, Mapping):
        return {str(key): to_yaml_types(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_yaml_types(item) for item in value]
    if isinstance(value, (np.integer, np.floating)):
        return value.item()
    return value


def _definition_relative_path(location: str | Path, definition_path: Path) -> str:
    """Name a companion file relative to the definition that points at it, when possible.

    A definition and the files beside it are one unit, so naming them relative to
    the definition is what lets the set be moved, committed, or checked out on
    another machine and still load. A file outside the definition's own directory
    cannot be reached that way and is named absolutely.
    """
    target = Path(location).expanduser().resolve()
    directory = definition_path.expanduser().resolve().parent
    try:
        return target.relative_to(directory).as_posix()
    except ValueError:
        return str(target)


def _create_tcp_xform(path: str, translation: tuple[float, float, float]) -> None:
    """Create the configured asset-local TCP frame beneath its parent link."""
    from isaacsim.core.experimental.prims import XformPrim

    stage_utils.define_prim(path, "Xform")
    XformPrim(path, reset_xform_op_properties=True).set_local_poses(translations=np.asarray([translation]))
