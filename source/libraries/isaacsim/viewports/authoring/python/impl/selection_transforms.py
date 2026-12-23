# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Shared pivots and hierarchy-aware authored group transforms (row-vector matrices)."""

from __future__ import annotations

import hashlib
import json
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Final, TypedDict

import numpy as np

if TYPE_CHECKING:
    from pxr import Usd

__all__ = ["SelectionFrame", "TransformPose", "rotation", "scale_factors"]

#: Largest number of prims one group gesture or selection frame accepts.
MAX_TRANSFORM_PATHS: Final[int] = 128
#: Smallest relative scale factor a gesture update accepts.
MIN_SCALE_FACTOR: Final[float] = 0.001
#: Largest relative scale factor a gesture update accepts.
MAX_SCALE_FACTOR: Final[float] = 1000.0
#: Seconds an authored transform gesture stays active after its last command; ``LiveManipulation`` uses the same.
GESTURE_LEASE_SECONDS: Final[float] = 3.0


class SelectionFrame(TypedDict):
    """Pivot and write targets of a selection, as ``AuthoringSession.selection_frame`` returns them."""

    #: Selected prim paths in selection order, without duplicates.
    paths: list[str]
    #: Selected prims that a gesture writes, which excludes prims that a selected ancestor moves.
    roots: list[str]
    #: Stable identifier of the selection, for matching captured world matrices.
    pivot_key: str
    #: Sixteen row-major values of the pivot's world transform.
    matrix: list[float]


class TransformPose(TypedDict):
    """World pose of a transform gesture's pivot."""

    #: World position ``[x, y, z]``.
    position: list[float]
    #: World orientation as an ``[x, y, z, w]`` unit quaternion.
    orientation: list[float]


def scale_factors(value: Sequence[float]) -> np.ndarray:
    """Validate bounded local-axis scale relative to a gesture's starting pose.

    Args:
        value: Three finite factors from 0.001 to 1000.

    Returns:
        Validated scale factors.

    Raises:
        ValueError: A factor is outside the supported range or the shape is invalid.

    Example:

        .. code-block:: python

            print(scale_factors([2, 1, 0.5]).tolist())  # [2.0, 1.0, 0.5]
    """
    factors = np.asarray(value, dtype=float)
    if (
        factors.shape != (3,)
        or not np.isfinite(factors).all()
        or np.any(factors < MIN_SCALE_FACTOR)
        or np.any(factors > MAX_SCALE_FACTOR)
    ):
        raise ValueError(
            f"Scale requires three finite factors from {MIN_SCALE_FACTOR} to {MAX_SCALE_FACTOR}, got {value!r}"
        )
    return factors


def rotation(matrix: Sequence[float] | np.ndarray) -> np.ndarray:
    """Extract a proper rotation, rejecting singular and mirrored transforms.

    Args:
        matrix: Row-vector transform containing 16 values, flattened or arranged as a 4-by-4 matrix.

    Returns:
        Orthonormal 3-by-3 rotation with scale and shear removed.

    Raises:
        ValueError: The matrix has the wrong shape, or its linear part is nonfinite, mirrored, or singular.
        numpy.linalg.LinAlgError: Rotation decomposition does not converge.

    Example:

        .. code-block:: python

            axes = rotation(np.diag([2.0, 3.0, 4.0, 1.0]))
            assert np.allclose(axes, np.eye(3))
    """
    linear = np.asarray(matrix, dtype=float).reshape(4, 4)[:3, :3]
    if not np.isfinite(linear).all():
        raise ValueError("Transform must be finite")
    u, singular, v = np.linalg.svd(linear)
    result = u @ v
    if min(singular) < 1e-8 or np.linalg.det(result) < 0:
        raise ValueError("Mirrored or singular transforms cannot be manipulated")
    return result


def can_transform(stage: Usd.Stage, path: str) -> bool:
    """Check whether a prim supports direct transform authoring.

    Args:
        stage: Stage containing the prim.
        path: Absolute prim path.

    Returns:
        Whether the prim is transformable and outside instance proxies and prototypes.
    """
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(path) if path else None
    return bool(prim and UsdGeom.Xformable(prim) and not prim.IsInstanceProxy() and not prim.IsInPrototype())


def selection_frame(
    stage: Usd.Stage, paths: Sequence[str], matrices: Mapping[str, Sequence[float]] | None = None
) -> SelectionFrame:
    """Compute effective roots and the combined bounds pivot using the active prim's axes.

    Args:
        stage: Stage containing the selected prims.
        paths: Selected prim paths in selection order. The last path supplies the pivot axes.
            Duplicate paths are removed while preserving order.
        matrices: Optional world transforms keyed by every selected path, each containing 16 row-vector values.
            Pass None to read authored world transforms from the stage.

    Returns:
        The deduplicated paths, effective roots, stable pivot key, and flattened row-major pivot matrix. Roots
        exclude descendants transformed by a selected ancestor, unless a transform-stack reset separates them. A
        single prim uses its origin; groups use their bounds center.

    Raises:
        ValueError: The selection is empty, exceeds MAX_TRANSFORM_PATHS, contains an ineligible prim, or
            contains an invalid, mirrored, or singular transform.
        KeyError: A supplied matrix mapping omits a selected path.
        numpy.linalg.LinAlgError: Rotation decomposition does not converge.

    Example:

        .. code-block:: python

            frame = selection_frame(session.stage, ["/World/Cube", "/World/Sphere"])
            pivot = np.asarray(frame["matrix"]).reshape(4, 4)
            print(frame["roots"], pivot[3, :3])
    """
    from pxr import Gf, Usd, UsdGeom

    paths = list(dict.fromkeys(paths))
    if not paths or len(paths) > MAX_TRANSFORM_PATHS:
        raise ValueError(f"Group manipulation supports 1 to {MAX_TRANSFORM_PATHS} prims, got {len(paths)}")
    if any(not can_transform(stage, path) for path in paths):
        raise ValueError("Every selected prim must be transformable and outside instances and prototypes")
    selected, roots = set(paths), []
    for path in paths:
        current = stage.GetPrimAtPath(path)
        while current and not current.IsPseudoRoot():
            xform = UsdGeom.Xformable(current)
            if xform and xform.GetResetXformStack():
                break
            current = current.GetParent()
            if str(current.GetPath()) in selected:
                break
        if (
            not current
            or current.IsPseudoRoot()
            or str(current.GetPath()) not in selected
            or str(current.GetPath()) == path
        ):
            roots.append(path)
    cache = UsdGeom.XformCache()
    worlds = {
        path: np.asarray(
            matrices[path] if matrices is not None else cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
        ).reshape(4, 4)
        for path in paths
    }
    for matrix in worlds.values():
        rotation(matrix)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"])
    corners = []
    for path in roots:
        local = bbox.ComputeUntransformedBound(stage.GetPrimAtPath(path))
        bounds = Gf.BBox3d(
            local.GetRange(), local.GetMatrix() * Gf.Matrix4d(*worlds[path].reshape(-1))
        ).ComputeAlignedRange()
        corners.extend(
            [worlds[path][3, :3]] if bounds.IsEmpty() else [np.asarray(bounds.GetMin()), np.asarray(bounds.GetMax())]
        )
    center = worlds[paths[0]][3, :3] if len(paths) == 1 else (np.min(corners, axis=0) + np.max(corners, axis=0)) / 2
    matrix = np.eye(4)
    matrix[:3, :3] = rotation(worlds[paths[-1]])
    matrix[3, :3] = center
    key = paths[0] if len(paths) == 1 else "selection:" + hashlib.sha256(json.dumps(paths).encode()).hexdigest()[:24]
    return {"paths": paths, "roots": roots, "pivot_key": key, "matrix": matrix.reshape(-1).tolist()}


@dataclass(slots=True)
class _Target:
    """Starting state of one prim that a gesture writes."""

    world: np.ndarray
    local: np.ndarray
    parent_inverse: np.ndarray
    reset: bool


class TransformGesture:
    """State of one owner's authored transform gesture over a selection, from begin to its last command.

    The authoring session owns the gesture, its edit layer and its lock; this class only computes and authors the
    prims' local transforms.

    Args:
        stage: Stage containing the selected prims.
        identity: Owner, gesture identifier and selected paths that later commands must repeat.
        sequence: Sequence of the begin command.
        space: ``"Local"`` to scale along the active prim's axes, or ``"World"`` for the world axes.
        before: Edit layer text to restore on cancellation.

    Raises:
        ValueError: The selection is not supported; see :func:`selection_frame`.
        numpy.linalg.LinAlgError: A parent transform is singular or rotation decomposition does not converge.
    """

    def __init__(
        self, stage: Usd.Stage, identity: tuple[str, str, tuple[str, ...]], sequence: int, space: str, before: str
    ) -> None:
        from pxr import Gf, UsdGeom

        frame = selection_frame(stage, identity[2])
        cache = UsdGeom.XformCache()
        self._targets: dict[str, _Target] = {}
        for path in frame["roots"]:
            prim = stage.GetPrimAtPath(path)
            xform = UsdGeom.Xformable(prim)
            reset = xform.GetResetXformStack()
            parent = np.eye(4) if reset else np.asarray(cache.GetParentToWorldTransform(prim))
            self._targets[path] = _Target(
                world=np.asarray(cache.GetLocalToWorldTransform(prim)),
                local=np.asarray(xform.GetLocalTransformation()),
                parent_inverse=np.linalg.inv(parent),
                reset=reset,
            )
        self._pivot = np.asarray(frame["matrix"]).reshape(4, 4)
        self._basis = self._pivot[:3, :3] if space == "Local" else np.eye(3)
        q = Gf.Matrix3d(*self._pivot[:3, :3].reshape(-1)).ExtractRotation().GetQuat()
        #: Owner, gesture identifier and selected paths.
        self.identity = identity
        #: Edit layer text from before the gesture.
        self.before = before
        #: Sequence of the last accepted command.
        self.sequence = sequence - 1
        #: Monotonic time after which the gesture no longer blocks other edits.
        self.deadline = 0.0
        #: Current pivot pose.
        self.pose: TransformPose = {
            "position": self._pivot[3, :3].tolist(),
            "orientation": [*q.GetImaginary(), q.GetReal()],
        }

    def prepare_update(
        self, position: Sequence[float], orientation: Sequence[float], scale: Sequence[float]
    ) -> tuple[TransformPose, dict[str, np.ndarray]]:
        """Compute the local transforms that move the pivot to a world pose.

        Args:
            position: Pivot world position.
            orientation: Pivot world orientation as an xyzw unit quaternion.
            scale: Relative scale along the gesture's axes.

        Returns:
            The validated pivot pose and each written prim's local matrix.

        Raises:
            ValueError: The pose is not finite, the orientation is not a unit quaternion, or the scale is invalid.
        """
        # Loaded on use, so importing the session does not load the native bindings.
        from isaacsim.viewports.authoring.bindings._bindings import pose_values
        from pxr import Gf

        position, orientation = pose_values(position, orientation)
        factors = scale_factors(scale)
        x, y, z, w = map(float, orientation[0])
        desired = np.asarray(Gf.Matrix3d(Gf.Quatd(w, Gf.Vec3d(x, y, z))))
        delta = np.eye(4)
        delta[:3, :3] = self._basis.T @ np.diag(factors) @ self._basis @ self._pivot[:3, :3].T @ desired
        delta[3, :3] = position[0] - self._pivot[3, :3] @ delta[:3, :3]
        locals_ = {path: target.world @ delta @ target.parent_inverse for path, target in self._targets.items()}
        return {"position": position[0].tolist(), "orientation": orientation[0].tolist()}, locals_

    def author(self, stage: Usd.Stage, locals_: Mapping[str, np.ndarray]) -> None:
        """Author each written prim's local matrix as a single matrix operation.

        Args:
            stage: Stage containing the prims.
            locals_: Local matrix of each written prim, from :meth:`prepare_update`.
        """
        from pxr import Gf, UsdGeom

        for path, local in locals_.items():
            xform = UsdGeom.Xformable(stage.GetPrimAtPath(path))
            xform.MakeMatrixXform().Set(Gf.Matrix4d(*local.reshape(-1)))
            xform.SetResetXformStack(self._targets[path].reset)

    def initial_locals(self) -> dict[str, np.ndarray]:
        """Return each written prim's local matrix from before the gesture.

        Returns:
            Local matrix of each written prim.
        """
        return {path: target.local for path, target in self._targets.items()}
