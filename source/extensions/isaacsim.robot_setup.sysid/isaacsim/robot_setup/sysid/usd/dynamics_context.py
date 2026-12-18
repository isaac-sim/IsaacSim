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

"""Build the analytical fixed-base dynamics context from an articulation on a USD stage."""

from __future__ import annotations

import traceback
from collections.abc import Sequence
from typing import TYPE_CHECKING

import carb
import numpy as np

from ..calibration.regressor import AnalyticalDynamicsContext, UnmappedSubtreeLink
from .kinematics import (
    UsdJointEdge,
    child_to_parent_body_transform,
    matrix_to_spatial_motion_transform,
    usd_joint_local_transform,
)

if TYPE_CHECKING:
    from pxr import Usd

    from ..calibration.parameter_space import ParameterBaselineState


def build_fixed_base_context_from_usd(
    stage: Usd.Stage | None,
    link_paths: Sequence[str],
    joint_paths: Sequence[str],
    baseline: ParameterBaselineState,
) -> AnalyticalDynamicsContext | None:
    """Build a conservative fixed-base serial context from USD paths.

    The current RNEA context represents one moving link per optimized DOF. A
    fixed base link, when present, is treated as the parent of the first moving
    link and is not included in the returned inertial parameter rows.

    Args:
        stage: USD stage used by the operation.
        link_paths: Value supplied for ``link_paths``.
        joint_paths: Value supplied for ``joint_paths``.
        baseline: Baseline model parameters.

    Returns:
        Result produced by the operation.
    """
    if stage is None or not joint_paths:
        return None

    links = [str(path) for path in link_paths if str(path)]
    joints = [str(path) for path in joint_paths if str(path)]
    if not links or not joints:
        return None

    link_to_index = {path: idx for idx, path in enumerate(links)}
    child_paths: list[str] = []
    parent_paths: list[str | None] = []
    active_joint_paths: list[str] = []
    source_link_indices: list[int] = []
    motion_subspaces: list[np.ndarray] = []
    transforms = []
    warnings: list[str] = []

    for joint_path in joints:
        prim = stage.GetPrimAtPath(joint_path)
        if not prim or not prim.IsValid():
            return None

        parent_path, child_path = _joint_body_paths(prim)
        # body1 is the child frame used by the compact RNEA. Guessing it from
        # list position silently accepts reversed or incomplete USD joints.
        if child_path is None or child_path == parent_path:
            return None
        if child_path not in link_to_index:
            return None
        if parent_path in link_to_index and link_to_index[parent_path] >= link_to_index[child_path]:
            return None
        if child_path in child_paths:
            return None

        edge = _usd_joint_edge_from_prim(prim, len(child_paths), parent_path, child_path)
        if edge is None:
            return None

        child_paths.append(child_path)
        parent_paths.append(parent_path if parent_path in link_to_index else None)
        active_joint_paths.append(joint_path)
        source_link_indices.append(link_to_index[child_path])
        transforms.append(edge)
        subspace = _joint_motion_subspace(prim, edge)
        if subspace is None:
            return None
        motion_subspaces.append(subspace)

    child_to_context_index = {path: idx for idx, path in enumerate(child_paths)}
    parents = np.full(len(child_paths), -1, dtype=np.int64)
    for idx, parent_path in enumerate(parent_paths):
        if parent_path in child_to_context_index:
            parents[idx] = child_to_context_index[parent_path]
        if int(parents[idx]) >= idx:
            return None

    masses = np.ones(len(child_paths), dtype=np.float64)
    coms = np.zeros((len(child_paths), 3), dtype=np.float64)
    for ctx_idx, path in enumerate(child_paths):
        source_idx = link_to_index[path]
        masses[ctx_idx] = max(float(baseline.link_masses.get(source_idx, 1.0)), 1e-9)
        com = np.asarray(baseline.link_com.get(source_idx, np.zeros(3)), dtype=np.float64).reshape(-1)
        if com.shape[0] == 3 and np.all(np.isfinite(com)):
            coms[ctx_idx] = com

    def xup_fn(link_index: int, q_value: float) -> np.ndarray:
        """Return the spatial motion transform from a link's parent to the link at a joint position.

        Raises:
            FloatingPointError: If the transform is not finite.
        """
        edge = transforms[link_index]
        matrix = child_to_parent_body_transform(edge, q_value)
        spatial = matrix_to_spatial_motion_transform(matrix)
        if not np.all(np.isfinite(spatial)):
            raise FloatingPointError(f"nonfinite_xup_transform: joint={edge.joint_path}, link={edge.body1_path}")
        return spatial

    gravity = _gravity_in_base_frame(stage, transforms, parents)

    return AnalyticalDynamicsContext(
        parents=parents,
        motion_subspaces=np.asarray(motion_subspaces, dtype=np.float64),
        xup_fn=xup_fn,
        gravity=gravity,
        link_masses=masses,
        link_coms=coms,
        source_link_indices=np.asarray(source_link_indices, dtype=np.int64),
        link_paths=tuple(child_paths),
        joint_paths=tuple(active_joint_paths),
        warnings=tuple(warnings),
        unmapped_subtree_links=_collect_unmapped_subtree_links(stage, links, link_to_index, child_to_context_index),
    )


def _gravity_in_base_frame(stage: Usd.Stage, transforms: list[UsdJointEdge], parents: np.ndarray) -> np.ndarray | None:
    """Rotate world gravity into the fixed base body frame.

    Args:
        stage: Stage containing the fixed-base articulation.
        transforms: Joint transforms ordered like the analytical context links.
        parents: Parent link indices for the analytical context.

    Returns:
        Spatial gravity expressed in the fixed base frame, or ``None`` when no
        fixed base can be resolved.
    """
    from pxr import Gf, Usd, UsdGeom

    for index, parent_index in enumerate(parents):
        if int(parent_index) >= 0:
            continue
        base_path = transforms[index].body0_path
        if not base_path:
            continue
        base_prim = stage.GetPrimAtPath(base_path)
        if not base_prim or not base_prim.IsValid():
            continue
        world = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(base_prim)
        gravity_linear = np.asarray(
            world.GetInverse().TransformDir(Gf.Vec3d(0.0, 0.0, -9.80665)),
            dtype=np.float64,
        )
        return np.concatenate((np.zeros(3, dtype=np.float64), gravity_linear))
    return None


def _collect_unmapped_subtree_links(
    stage: Usd.Stage,
    link_paths: list[str],
    link_to_index: dict[str, int],
    child_to_context_index: dict[str, int],
) -> tuple[UnmappedSubtreeLink, ...]:
    """Locate links absent from the compact context that hang below a mapped link.

    Unmapped joints (a gripper's fixed hand attachment, held finger joints) do
    not appear in the context, so their subtree's weight would otherwise vanish
    from the RNEA. Scans the stage below the links' common ancestor for *all*
    joint types — the mapped-joint list excludes fixed joints, which are exactly
    how end-effectors attach — and walks each unmapped link up to its nearest
    mapped ancestor, accumulating the rest-configuration transform.

    Args:
        stage: USD stage used by the operation.
        link_paths: Value supplied for ``link_paths``.
        link_to_index: Value supplied for ``link_to_index``.
        child_to_context_index: Value supplied for ``child_to_context_index``.

    Returns:
        Result produced by the operation.
    """
    from pxr import Gf, Sdf, Usd, UsdPhysics

    try:
        common = Sdf.Path(link_paths[0])
        for path in link_paths[1:]:
            common = common.GetCommonPrefix(Sdf.Path(path))
        root_prim = stage.GetPrimAtPath(common) if common and common != Sdf.Path.absoluteRootPath else None
        prims = Usd.PrimRange(root_prim, Usd.TraverseInstanceProxies()) if root_prim else stage.Traverse()
        child_to_parent: dict[str, tuple[str, Gf.Matrix4d]] = {}
        for prim in prims:
            if not prim.IsA(UsdPhysics.Joint):
                continue
            parent_path, child_path = _joint_body_paths(prim)
            if parent_path not in link_to_index or child_path not in link_to_index:
                continue
            if child_path in child_to_parent:
                continue
            joint = UsdPhysics.Joint(prim)
            rest = usd_joint_local_transform(joint, 1).GetInverse() * usd_joint_local_transform(joint, 0)
            child_to_parent[child_path] = (parent_path, rest)

        lumps: list[UnmappedSubtreeLink] = []
        for path in link_paths:
            if path in child_to_context_index:
                continue
            current = path
            to_ancestor = Gf.Matrix4d(1.0)
            visited = {current}
            while current in child_to_parent:
                parent_path, rest = child_to_parent[current]
                # Row-vector convention: appending on the right maps the original
                # link's coordinates one body further up the chain.
                to_ancestor = to_ancestor * rest
                if parent_path in visited:
                    break
                visited.add(parent_path)
                if parent_path in child_to_context_index:
                    arr = np.asarray(to_ancestor, dtype=np.float64).reshape(4, 4)
                    if not np.all(np.isfinite(arr)):
                        break
                    lumps.append(
                        UnmappedSubtreeLink(
                            context_link_index=child_to_context_index[parent_path],
                            source_link_index=link_to_index[path],
                            rotation=arr[:3, :3].T.copy(),
                            translation=arr[3, :3].copy(),
                        )
                    )
                    break
                current = parent_path
        return tuple(lumps)
    except Exception as exc:
        # Collecting optional lumped-link diagnostics must not abort presolve.
        carb.log_verbose(f"Unmapped subtree link collection failed: {exc}\n{traceback.format_exc()}")
        return ()


def _joint_body_paths(prim: Usd.Prim) -> tuple[str | None, str | None]:
    """Return the first target path of a joint's ``physics:body0`` and ``physics:body1`` relationships, or None each."""
    paths: list[str | None] = []
    for rel_name in ("physics:body0", "physics:body1"):
        rel = prim.GetRelationship(rel_name)
        targets = rel.GetTargets() if rel else []
        paths.append(str(targets[0]) if targets else None)
    return paths[0], paths[1]


def _usd_joint_edge_from_prim(
    prim: Usd.Prim,
    joint_index: int,
    parent_path: str | None,
    child_path: str,
) -> UsdJointEdge | None:
    """Build a joint edge for a revolute or prismatic joint prim.

    Returns:
        The edge, or None when the joint has another type or its local frames cannot be read.
    """
    from pxr import UsdPhysics

    if prim.IsA(UsdPhysics.RevoluteJoint):
        joint_type = "revolute"
    elif prim.IsA(UsdPhysics.PrismaticJoint):
        joint_type = "prismatic"
    else:
        return None
    base_joint = UsdPhysics.Joint(prim)
    try:
        local0 = usd_joint_local_transform(base_joint, 0)
        local1 = usd_joint_local_transform(base_joint, 1)
    except Exception:
        return None
    return UsdJointEdge(
        joint_path=str(prim.GetPath()),
        joint_index=joint_index,
        joint_type=joint_type,
        axis=_joint_axis(prim),
        body0_path=str(parent_path or ""),
        body1_path=str(child_path),
        local0=local0,
        local1=local1,
    )


def _joint_motion_subspace(prim: Usd.Prim, edge: UsdJointEdge) -> np.ndarray | None:
    """Joint motion subspace expressed in the child *body* frame.

    The axis token names a direction in the joint frame, but the RNEA state and
    inertial parameters live in the child body frame, and USD joints author a
    child-side joint frame (``localRot1``/``localPos1``) that is generally
    rotated and offset from the body frame. The subspace therefore carries the
    axis through ``R1`` and, for revolute joints, picks up the ``p1 x axis``
    linear coupling of a rotation axis that does not pass through the body
    origin.

    Args:
        prim: Value supplied for ``prim``.
        edge: Value supplied for ``edge``.

    Returns:
        Result produced by the operation.
    """
    from pxr import UsdPhysics

    axis = _joint_axis(prim)
    axis_index = {"X": 0, "Y": 1, "Z": 2}.get(axis)
    if axis_index is None:
        return None
    axis_joint = np.zeros(3, dtype=np.float64)
    axis_joint[axis_index] = 1.0
    local1 = np.asarray(edge.local1, dtype=np.float64).reshape(4, 4)
    # Row-vector convention: column-convention joint->body rotation is the
    # transpose of the upper 3x3 block; the joint origin sits at the bottom row.
    rotation = local1[:3, :3].T
    origin = local1[3, :3]
    axis_body = rotation @ axis_joint
    subspace = np.zeros(6, dtype=np.float64)
    if prim.IsA(UsdPhysics.RevoluteJoint):
        subspace[:3] = axis_body
        subspace[3:] = np.cross(origin, axis_body)
    elif prim.IsA(UsdPhysics.PrismaticJoint):
        subspace[3:] = axis_body
    else:
        return None
    return subspace


def _joint_axis(prim: Usd.Prim) -> str:
    """Return the upper-case axis token of a revolute or prismatic joint, or "Z" when it is unavailable."""
    from pxr import UsdPhysics

    if prim.IsA(UsdPhysics.RevoluteJoint):
        value = UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get()
    elif prim.IsA(UsdPhysics.PrismaticJoint):
        value = UsdPhysics.PrismaticJoint(prim).GetAxisAttr().Get()
    else:
        value = None
    return str(value or "Z").upper()
