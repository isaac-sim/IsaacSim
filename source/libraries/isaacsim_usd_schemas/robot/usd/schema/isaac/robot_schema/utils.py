# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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
# ruff: noqa: N802
# Methods intentionally mirror the PascalCase generated USD schema API
# (N802)
"""Utilities for Isaac robot schema traversal and updates."""

from __future__ import annotations

import logging
from collections import deque
from collections.abc import Callable
from typing import Any

import pxr
from pxr import UsdGeom, UsdPhysics  # noqa: F401 — UsdPhysics used via pxr.UsdPhysics
from usd.schema.isaac.robot_schema import *

logger = logging.getLogger(__name__)


def _get_world_transform_matrix(
    prim: pxr.Usd.Prim, time: pxr.Usd.TimeCode = pxr.Usd.TimeCode.Default()
) -> pxr.Gf.Matrix4d:
    """Return the composed world transform for *prim* at *time*.

    Pure-pxr replacement for ``omni.usd.get_world_transform_matrix``.

    Args:
        prim: Prim whose transform is composed.
        time: Time code used for transform evaluation.

    Returns:
        Composed world transform matrix.
    """
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(time)


_DEPRECATED_DOF_ATTRS: tuple[tuple[str, str, pxr.TfToken], ...] = (
    ("isaac:physics:Tr_X:DoFOffset", "TransX", pxr.UsdPhysics.Tokens.transX),
    ("isaac:physics:Tr_Y:DoFOffset", "TransY", pxr.UsdPhysics.Tokens.transY),
    ("isaac:physics:Tr_Z:DoFOffset", "TransZ", pxr.UsdPhysics.Tokens.transZ),
    ("isaac:physics:Rot_X:DoFOffset", "RotX", pxr.UsdPhysics.Tokens.rotX),
    ("isaac:physics:Rot_Y:DoFOffset", "RotY", pxr.UsdPhysics.Tokens.rotY),
    ("isaac:physics:Rot_Z:DoFOffset", "RotZ", pxr.UsdPhysics.Tokens.rotZ),
)
_DOF_OFFSET_ATTR = "isaac:physics:DofOffsetOpOrder"
_TOKEN_FALLBACK_ORDER = {name: index for index, (_, name, _) in enumerate(_DEPRECATED_DOF_ATTRS)}

# Robot paths that have already emitted "missing from schema" warnings (one-time per path).
_warned_missing_schema_joints: set[str] = set()
_warned_missing_schema_links: set[str] = set()


def _path_key(path: pxr.Sdf.Path | None) -> str | None:
    """Normalize a Sdf.Path to a plain string key.

    Args:
        path: The path to normalize.

    Returns:
        The path as a string, or None if not provided.

    """
    if not path:
        return None
    return str(path)


def _has_reference_point_api(prim: pxr.Usd.Prim) -> bool:
    """Check whether the deprecated IsaacReferencePointAPI is applied to a prim.

    The schema is not registered, so ``prim.HasAPI`` never reports it; the prim type info lists it.

    Args:
        prim: The prim to check.

    Returns:
        True if the prim's applied API schemas include IsaacReferencePointAPI.

    """
    return Classes.REFERENCE_POINT_API.value in prim.GetPrimTypeInfo().GetAppliedAPISchemas()


def _find_articulation_root(prim: pxr.Usd.Prim, sub_robot_paths: set[str] | None = None) -> pxr.Usd.Prim | None:
    """Return prim itself if it carries ArticulationRootAPI, else search its subtree.

    Args:
        prim: Starting prim to search from.
        sub_robot_paths: Paths of sub-robot prims whose subtrees are not searched.

    Returns:
        The prim carrying ArticulationRootAPI, or None if not found.

    """
    if prim.HasAPI(pxr.UsdPhysics.ArticulationRootAPI):
        return prim
    prim_range = iter(pxr.Usd.PrimRange(prim))
    for child in prim_range:
        if sub_robot_paths and str(child.GetPath()) in sub_robot_paths:
            prim_range.PruneChildren()
            continue
        if child.HasAPI(pxr.UsdPhysics.ArticulationRootAPI):
            return child
    return None


def _collect_deprecated_dof_values(joint_prim: pxr.Usd.Prim) -> dict[str, int]:
    """Collect authored deprecated DOF attributes and their order values.

    Args:
        joint_prim: The joint prim to inspect for deprecated DoFOffset attributes.

    Returns:
        Dict mapping token name (e.g. "RotX") to its order index value.

    """
    deprecated_values: dict[str, int] = {}
    for attr_name, token_name, _ in _DEPRECATED_DOF_ATTRS:
        attr = joint_prim.GetAttribute(attr_name)
        if not attr or not attr.HasAuthoredValueOpinion():
            continue
        value = attr.Get()
        if value is None:
            continue
        try:
            deprecated_values[token_name] = int(value)
        except (TypeError, ValueError, OverflowError):
            # Skip values that are not integers, such as NaN and infinite floats.
            continue
    return deprecated_values


def _remove_deprecated_dof_attrs(joint_prim: pxr.Usd.Prim, deprecated_tokens: set[str]) -> None:
    """Remove deprecated DOF attributes from the edit layer.

    Args:
        joint_prim: The joint prim containing deprecated attributes.
        deprecated_tokens: Set of token names (e.g. "RotX") whose attributes to remove.

    """
    if not deprecated_tokens:
        return
    edit_target = joint_prim.GetStage().GetEditTarget()
    prim_spec = edit_target.GetPrimSpecForScenePath(joint_prim.GetPath())
    if not prim_spec:
        return
    for attr_name, token_name, _ in _DEPRECATED_DOF_ATTRS:
        if token_name in deprecated_tokens and attr_name in prim_spec.attributes:
            prim_spec.RemoveProperty(prim_spec.attributes[attr_name])


def _collect_robot_prims(
    stage: pxr.Usd.Stage,
    prim: pxr.Usd.Prim,
    *,
    target_api: str,
    relation: Relations,
    include_predicate: Callable[[pxr.Usd.Prim], bool] | None = None,
    descend_predicate: Callable[[pxr.Usd.Prim], bool] | None = None,
    _visited: set[str] | None = None,
) -> list[pxr.Usd.Prim]:
    """Collect robot-related prims by walking schema relationships.

    Args:
        stage: The USD stage containing the prims.
        prim: The root prim to traverse.
        target_api: The API schema name to collect.
        relation: The robot relationship to traverse.
        include_predicate: Predicate to include a prim in results.
        descend_predicate: Predicate to descend into a prim's relationships.
        _visited: Internal set for cycle detection.

    Returns:
        List of collected USD prims matching the target API.

    """
    if not stage or not prim:
        return []

    # Cycle detection to prevent infinite recursion from self-referencing relationships
    if _visited is None:
        _visited = set()
    prim_path_str = str(prim.GetPath())
    if prim_path_str in _visited:
        return []
    _visited.add(prim_path_str)

    include_predicate = include_predicate or (lambda node: node.HasAPI(target_api))
    descend_predicate = descend_predicate or (lambda _node: False)

    # A robot prim is read through its relationships even when it also matches, for example a robot
    # prim that is also its own root link.
    if not prim.HasAPI(Classes.ROBOT_API.value):
        return [prim] if include_predicate(prim) else []

    relationship = prim.GetRelationship(relation.name)
    if not relationship:
        return []

    collected: list[pxr.Usd.Prim] = []
    for target in relationship.GetTargets():
        child = stage.GetPrimAtPath(target)
        if not child:
            continue
        if include_predicate(child):
            collected.append(child)
            continue
        if descend_predicate(child):
            collected.extend(
                _collect_robot_prims(
                    stage,
                    child,
                    target_api=target_api,
                    relation=relation,
                    include_predicate=include_predicate,
                    descend_predicate=descend_predicate,
                    _visited=_visited,
                )
            )
    return collected


def _is_single_dof_joint(joint_prim: pxr.Usd.Prim) -> bool:
    """Check if joint is a single-DOF or zero-DOF type (Revolute, Prismatic, Fixed).

    Args:
        joint_prim: The joint prim to inspect.

    Returns:
        True if the joint is Revolute, Prismatic, or Fixed.

    """
    return (
        joint_prim.IsA(pxr.UsdPhysics.RevoluteJoint)
        or joint_prim.IsA(pxr.UsdPhysics.PrismaticJoint)
        or joint_prim.IsA(pxr.UsdPhysics.FixedJoint)
    )


def UpdateDeprecatedJointDofOrder(joint_prim: pxr.Usd.Prim) -> bool:
    """Update isaac:physics:DofOffsetOpOrder using legacy attributes when applicable.

    Migrates deprecated per-axis DoFOffset attributes to the new DofOffsetOpOrder
    token array format. If the joint already has a DofOffsetOpOrder authored, the
    tokens are re-sorted according to the deprecated order values. After migration,
    removes the deprecated attributes from the current edit layer.

    For single-DOF joints (Revolute, Prismatic) and zero-DOF joints (Fixed), the
    DofOffsetOpOrder is not authored since ordering is not meaningful. Deprecated
    attributes are still removed.

    Args:
        joint_prim: The joint prim to update.

    Returns:
        True if migration was performed, False otherwise.

    """
    if not joint_prim:
        return False
    if not joint_prim.IsA(pxr.UsdPhysics.Joint):
        return False

    # Step 1: Collect deprecated attribute values
    deprecated_values = _collect_deprecated_dof_values(joint_prim)
    if not deprecated_values:
        return False

    # Step 2: For single-DOF joints, just remove deprecated attrs without authoring OP order
    if _is_single_dof_joint(joint_prim):
        _remove_deprecated_dof_attrs(joint_prim, set(deprecated_values.keys()))
        return True

    # Step 3: Get existing DofOffsetOpOrder or build from deprecated values
    dof_attr = joint_prim.GetAttribute(_DOF_OFFSET_ATTR)
    existing_tokens: list[str] = []
    if dof_attr and dof_attr.HasAuthoredValueOpinion():
        value = dof_attr.Get()
        if value:
            existing_tokens = list(value)

    # Step 4: Build the final token list
    if existing_tokens:
        # Re-sort existing tokens using deprecated order values where they overlap
        def sort_key(token: str) -> tuple[int, int, int]:
            if token in deprecated_values:
                return (0, deprecated_values[token], _TOKEN_FALLBACK_ORDER.get(token, 0))
            # Tokens not in deprecated values keep their relative order at the end
            return (1, existing_tokens.index(token), 0)

        ordered_tokens = sorted(existing_tokens, key=sort_key)
    else:
        # Build from deprecated values only
        entries = [(order_idx, token) for token, order_idx in deprecated_values.items()]
        entries.sort(key=lambda item: (item[0], _TOKEN_FALLBACK_ORDER.get(item[1], item[0])))
        ordered_tokens = [token for _, token in entries]

    # Step 5: Author the new attribute
    if not dof_attr:
        dof_attr = joint_prim.CreateAttribute(_DOF_OFFSET_ATTR, pxr.Sdf.ValueTypeNames.TokenArray, False)
    dof_attr.Set(pxr.Vt.TokenArray(ordered_tokens))

    # Step 6: Remove deprecated attributes
    _remove_deprecated_dof_attrs(joint_prim, set(deprecated_values.keys()))

    return True


def _discover_articulation_prims(
    stage: pxr.Usd.Stage, robot_prim: pxr.Usd.Prim
) -> tuple[list[pxr.Usd.Prim], list[pxr.Usd.Prim]]:
    """Discover all links and joints by traversing the articulation graph.

    Uses the same logic as PopulateRobotSchemaFromArticulation to find all
    connected rigid bodies and joints.

    Args:
        stage: The USD stage containing the robot.
        robot_prim: The USD prim representing the robot.

    Returns:
        Tuple of (discovered_links, discovered_joints).

    """
    if not stage or not robot_prim:
        return [], []

    robot_path_str = str(robot_prim.GetPath())
    sub_robot_paths: set[str] = set()
    for child in pxr.Usd.PrimRange(robot_prim):
        child_path_str = str(child.GetPath())
        if child_path_str != robot_path_str and child.HasAPI(Classes.ROBOT_API.value):
            sub_robot_paths.add(child_path_str)

    def _under_sub_robot(path_str: str) -> bool:
        return any(path_str == sp or path_str.startswith(sp + "/") for sp in sub_robot_paths)

    # A root inside a sub-robot belongs to that robot.
    articulation_root = _find_articulation_root(robot_prim, sub_robot_paths)
    if articulation_root is None:
        return [], []

    root_link = articulation_root
    articulation_joints = [
        prim
        for prim in pxr.Usd.PrimRange(robot_prim)
        if prim.IsA(pxr.UsdPhysics.Joint) and not _under_sub_robot(str(prim.GetPath()))
    ]

    root_joint = None
    if articulation_root.IsA(pxr.UsdPhysics.Joint):
        root_joint = articulation_root
        candidate_path = GetJointBodyRelationship(root_joint, 0) or GetJointBodyRelationship(root_joint, 1)
        if candidate_path:
            root_link = stage.GetPrimAtPath(candidate_path)
    if not root_link:
        return [], [root_joint] if root_joint else []

    root_link_key = str(root_link.GetPath())
    body_to_joints: dict[str, list[tuple[pxr.Usd.Prim, int]]] = {}
    for joint_prim in articulation_joints:
        for body_index in (0, 1):
            body_path = GetJointBodyRelationship(joint_prim, body_index)
            key = _path_key(body_path)
            if not key:
                continue
            body_to_joints.setdefault(key, []).append((joint_prim, body_index))
            if not root_joint and root_link_key and key == root_link_key:
                root_joint = joint_prim

    queue: deque[pxr.Usd.Prim] = deque()
    visited_links: set[str] = set()
    visited_joints: set[str] = set()
    ordered_links: list[pxr.Usd.Prim] = []
    ordered_joints: list[pxr.Usd.Prim] = []

    if root_joint:
        ordered_joints.append(root_joint)
        visited_joints.add(str(root_joint.GetPath()))

    if root_link:
        queue.append(root_link)

    while queue:
        link_prim = queue.popleft()
        if not link_prim:
            continue
        link_key = str(link_prim.GetPath())
        if link_key in visited_links:
            continue
        visited_links.add(link_key)

        if link_key in sub_robot_paths:
            continue
        if any(link_key.startswith(sp + "/") for sp in sub_robot_paths):
            continue

        if link_prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            ordered_links.append(link_prim)

        for joint_prim, body_index in body_to_joints.get(link_key, []):
            joint_key = str(joint_prim.GetPath())
            if joint_key not in visited_joints:
                ordered_joints.append(joint_prim)
                visited_joints.add(joint_key)

            other_index = 1 - body_index
            other_path = GetJointBodyRelationship(joint_prim, other_index)
            if not other_path:
                continue
            other_key = str(other_path)
            if other_key in visited_links:
                continue
            other_prim = stage.GetPrimAtPath(other_path)
            if other_prim:
                queue.append(other_prim)

    return ordered_links, ordered_joints


def GetAllRobotJoints(
    stage: pxr.Usd.Stage, robot_link_prim: pxr.Usd.Prim, parse_nested_robots: bool = True
) -> list[pxr.Usd.Prim]:
    """Return all the joints of the robot.

    Retrieves joints from the robot schema relationships and supplements with
    any missing joints discovered through articulation traversal. Missing joints
    are appended to the end of the list and a warning is issued.
    When neither finds any, a robot prim that is itself a joint is returned on
    its own.

    Args:
        stage: The USD stage containing the robot.
        robot_link_prim: The USD prim representing the robot link.
        parse_nested_robots: Whether to parse nested robots for joints.

    Returns:
        A list of prims representing the joints of the robot.

    Example:

    .. code-block:: python

        joints = GetAllRobotJoints(stage, robot_root_prim)

    """
    if not stage or not robot_link_prim:
        return []

    def _descend(child: pxr.Usd.Prim) -> bool:
        """Decide whether to descend into a child prim.

        Args:
            child: The child prim to evaluate.

        Returns:
            True if nested robots should be parsed for this prim.

        """
        return parse_nested_robots and child.HasAPI(Classes.ROBOT_API.value)

    schema_joints = _collect_robot_prims(
        stage,
        robot_link_prim,
        target_api=Classes.JOINT_API.value,
        relation=Relations.ROBOT_JOINTS,
        descend_predicate=_descend,
    )

    _, discovered_joints = _discover_articulation_prims(stage, robot_link_prim)

    schema_joint_paths = {str(j.GetPath()) for j in schema_joints}
    missing_joints = [j for j in discovered_joints if str(j.GetPath()) not in schema_joint_paths]

    if missing_joints:
        robot_path = str(robot_link_prim.GetPath())
        missing_paths = [str(j.GetPath()) for j in missing_joints]
        if robot_path not in _warned_missing_schema_joints:
            _warned_missing_schema_joints.add(robot_path)
            logger.warning(
                f"Robot at {robot_link_prim.GetPath()} has joints missing from schema relationship: {missing_paths}"
            )
        schema_joints.extend(missing_joints)

    if not schema_joints and robot_link_prim.HasAPI(Classes.JOINT_API.value):
        # A robot with no listed or discovered joints that is itself a joint is its own joint.
        schema_joints.append(robot_link_prim)

    return schema_joints


def GetAllRobotLinks(
    stage: pxr.Usd.Stage, robot_link_prim: pxr.Usd.Prim, include_reference_points: bool = False
) -> list[pxr.Usd.Prim]:
    """Return all the links of the robot.

    Retrieves links from the robot schema relationships and supplements with
    any missing links discovered through articulation traversal. Missing links
    are appended to the end of the list and a warning is issued.
    When neither finds any, a robot prim that is itself a link (such as a
    single-body robot) is returned on its own.

    Args:
        stage: The USD stage containing the robot.
        robot_link_prim: The USD prim representing the robot link.
        include_reference_points: Whether to include reference points as links.

    Returns:
        A list of prims representing the links of the robot.

    Example:

    .. code-block:: python

        links = GetAllRobotLinks(stage, robot_root_prim)

    """
    if not stage or not robot_link_prim:
        return []

    def _include(prim: pxr.Usd.Prim) -> bool:
        """Decide whether a prim should be included as a link.

        Args:
            prim: The prim to evaluate.

        Returns:
            True if the prim should be treated as a link.

        """
        if prim.HasAPI(Classes.LINK_API.value):
            return True
        if not include_reference_points:
            return False
        if _has_reference_point_api(prim):
            logger.warning(f"{prim.GetPath()} has ReferencePointAPI which is deprecated. Use SiteAPI instead.")
            return True
        return prim.HasAPI(Classes.SITE_API.value)

    schema_links = _collect_robot_prims(
        stage,
        robot_link_prim,
        target_api=Classes.LINK_API.value,
        relation=Relations.ROBOT_LINKS,
        include_predicate=_include,
        descend_predicate=lambda prim: prim.HasAPI(Classes.ROBOT_API.value),
    )

    discovered_links, _ = _discover_articulation_prims(stage, robot_link_prim)

    schema_link_paths = {str(lnk.GetPath()) for lnk in schema_links}
    missing_links = [lnk for lnk in discovered_links if str(lnk.GetPath()) not in schema_link_paths]

    if missing_links:
        robot_path = str(robot_link_prim.GetPath())
        missing_paths = [str(lnk.GetPath()) for lnk in missing_links]
        if robot_path not in _warned_missing_schema_links:
            _warned_missing_schema_links.add(robot_path)
            logger.warning(
                f"Robot at {robot_link_prim.GetPath()} has links missing from schema relationship: {missing_paths}"
            )
        schema_links.extend(missing_links)

    if not schema_links and _include(robot_link_prim):
        # A single-body robot with no listed or discovered links that is itself a link is its own link.
        schema_links.append(robot_link_prim)

    return schema_links


def GetAllRobotComponents(stage: pxr.Usd.Stage, robot_prim: pxr.Usd.Prim) -> list[pxr.Usd.Prim]:
    """Return every prim in a robot's subtree that applies an Isaac robot-schema API.

    Descends ``robot_prim`` (depth-first prim-tree order) and returns prims tagged with any
    of: ``IsaacRobotAPI`` (nested sub-robots), ``IsaacLinkAPI``, ``IsaacJointAPI``,
    ``IsaacSiteAPI``, ``IsaacReferencePointAPI``. Callers filter by API as needed.

    This is a pure schema query — it does not assign frame relationships, parent links, or
    any consumer-specific semantics; consumers reconstruct those from the returned prims.

    Args:
        stage: The USD stage containing the robot.
        robot_prim: Prim whose subtree to walk (typically an ``IsaacRobotAPI``-bearing prim).

    Returns:
        Prims in depth-first descent order. Empty on invalid input or no schema-tagged
        descendants.
    """
    components: list[pxr.Usd.Prim] = []
    if not stage or not robot_prim:
        return components
    isaac_apis = (
        Classes.ROBOT_API.value,
        Classes.LINK_API.value,
        Classes.JOINT_API.value,
        Classes.SITE_API.value,
    )
    for descendant in pxr.Usd.PrimRange(robot_prim):
        if any(descendant.HasAPI(api) for api in isaac_apis) or _has_reference_point_api(descendant):
            components.append(descendant)
    return components


def GetAllNamedPoses(stage: pxr.Usd.Stage, robot_prim: pxr.Usd.Prim) -> list[pxr.Usd.Prim]:
    """Return all named pose prims for the robot from the schema relationship.

    Args:
        stage: The USD stage containing the robot.
        robot_prim: The USD prim representing the robot (must have Robot API).

    Returns:
        A list of prims representing the robot's named poses, in relationship order.

    Example:

    .. code-block:: python

        named_poses = GetAllNamedPoses(stage, robot_prim)

    """
    if not stage or not robot_prim or not robot_prim.HasAPI(Classes.ROBOT_API.value):
        return []
    rel = robot_prim.GetRelationship(Relations.NAMED_POSES.name)
    if not rel:
        return []
    prims = []
    for target in rel.GetTargets():
        prim = stage.GetPrimAtPath(target)
        if prim and prim.IsValid():
            prims.append(prim)
    return prims


def GetNamedPoseStartLink(named_pose_prim: pxr.Usd.Prim) -> pxr.Sdf.Path | None:
    """Get the start link path from a named pose prim.

    Args:
        named_pose_prim: The named pose prim.

    Returns:
        The target path of the start link relationship, or None.

    """
    if not named_pose_prim:
        return None
    rel = named_pose_prim.GetRelationship(Relations.POSE_START_LINK.name)
    if not rel:
        return None
    targets = rel.GetTargets()
    return targets[0] if targets else None


def GetNamedPoseEndLink(named_pose_prim: pxr.Usd.Prim) -> pxr.Sdf.Path | None:
    """Get the end link path from a named pose prim.

    Args:
        named_pose_prim: The named pose prim.

    Returns:
        The target path of the end link relationship, or None.

    """
    if not named_pose_prim:
        return None
    rel = named_pose_prim.GetRelationship(Relations.POSE_END_LINK.name)
    if not rel:
        return None
    targets = rel.GetTargets()
    return targets[0] if targets else None


def GetNamedPoseJoints(named_pose_prim: pxr.Usd.Prim) -> list[pxr.Sdf.Path]:
    """Get the joint paths from a named pose prim.

    Args:
        named_pose_prim: The named pose prim.

    Returns:
        List of joint target paths, in order.

    """
    if not named_pose_prim:
        return []
    rel = named_pose_prim.GetRelationship(Relations.POSE_JOINTS.name)
    if not rel:
        return []
    return list(rel.GetTargets())


def GetNamedPoseJointValues(named_pose_prim: pxr.Usd.Prim) -> list[float] | None:
    """Get the joint values from a named pose prim.

    Args:
        named_pose_prim: The named pose prim.

    Returns:
        The joint values array, or None if not authored.

    """
    if not named_pose_prim:
        return None
    attr = named_pose_prim.GetAttribute(Attributes.POSE_JOINT_VALUES.name)
    if not attr:
        return None
    return attr.Get()


def GetNamedPoseJointFixed(named_pose_prim: pxr.Usd.Prim) -> list[bool] | None:
    """Get the joint fixed mask from a named pose prim.

    Args:
        named_pose_prim: The named pose prim.

    Returns:
        The joint fixed array, or None if not authored.

    """
    if not named_pose_prim:
        return None
    attr = named_pose_prim.GetAttribute(Attributes.POSE_JOINT_FIXED.name)
    if not attr:
        return None
    return attr.Get()


def GetNamedPoseValid(named_pose_prim: pxr.Usd.Prim) -> bool | None:
    """Get the valid flag from a named pose prim.

    Args:
        named_pose_prim: The named pose prim.

    Returns:
        The valid value, or None if not authored.

    """
    if not named_pose_prim:
        return None
    attr = named_pose_prim.GetAttribute(Attributes.POSE_VALID.name)
    if not attr:
        return None
    return attr.Get()


class RobotLinkNode:
    """Node in the robot's kinematic tree structure.

    Stores the link prim, parent relationship, and joint connection
    used when building a hierarchical robot representation.

    Args:
        prim: The USD prim representing this link.
        parentLink: The parent link node, if any.
        joint: The joint prim connecting this link to its parent.

    Example:

    .. code-block:: python

        root_node = RobotLinkNode(root_prim)

    """

    def __init__(self, prim: pxr.Usd.Prim, parentLink: RobotLinkNode = None, joint: pxr.Usd.Prim = None) -> None:
        self.prim = prim
        if prim:
            self.path = prim.GetPath()
            self.name = prim.GetName()
        else:
            self.path = None
            self.name = None
        self._parent = parentLink
        self._children = []
        self._joints = []
        self._joint_to_parent = joint

    def add_child(self, child: RobotLinkNode) -> None:
        """Add a child link node to this node.

        Args:
            child: The child node to attach.

        Example:

        .. code-block:: python

            node.add_child(child_node)

        """
        self.children.append(child)

    @property
    def children(self) -> list[RobotLinkNode]:
        """List of child nodes.

        Returns:
            List of child link nodes.

        Example:

        .. code-block:: python

            children = node.children

        """
        return self._children

    @property
    def parent(self) -> RobotLinkNode | None:
        """Parent node.

        Returns:
            The parent link node, or None if this is the root.

        Example:

        .. code-block:: python

            parent = node.parent

        """
        return self._parent


def GetJointBodyRelationship(joint_prim: pxr.Usd.Prim, bodyIndex: int) -> pxr.Sdf.Path | None:
    """Get the relationship target for a joint's body connection.

    Args:
        joint_prim: The USD prim representing the joint.
        bodyIndex: Index of the body (0 or 1) to get the relationship for.

    Returns:
        The target path of the body relationship, or None if not found or excluded from articulation.

    Example:

    .. code-block:: python

        body_path = GetJointBodyRelationship(joint_prim, 0)

    """
    joint = pxr.UsdPhysics.Joint(joint_prim)
    if not joint:
        return None
    # Ignoring joints with ExcludeFromArticulation to avoid graph instances
    exclude_from_articulation = joint.GetExcludeFromArticulationAttr()
    if exclude_from_articulation and exclude_from_articulation.Get():
        return None
    return _get_joint_body_target(joint, bodyIndex)


def _get_joint_body_target(joint: pxr.UsdPhysics.Joint, body_index: int) -> pxr.Sdf.Path | None:
    """Return the first target of a joint's body relationship, ignoring ExcludeFromArticulation.

    Args:
        joint: The USD physics joint.
        body_index: Index of the body (0 or 1).

    Returns:
        The first body target, or None if the index is invalid or the relationship has no targets.

    """
    rel = None
    if body_index == 0:
        rel = joint.GetBody0Rel()
    elif body_index == 1:
        rel = joint.GetBody1Rel()
    if rel:
        targets = rel.GetTargets()
        if targets:
            return targets[0]
    return None


def PrintRobotTree(root: RobotLinkNode, indent: int = 0) -> None:
    """Print a visual representation of the robot link tree structure.

    Args:
        root: The root node of the robot link tree.
        indent: Number of spaces to indent each level.

    Example:

    .. code-block:: python

        PrintRobotTree(root_node)

    """
    print(" " * indent + root.name)
    for child in root.children:
        PrintRobotTree(child, indent + 2)


def GetJointLocalTransform(joint: pxr.UsdPhysics.Joint, bodyIndex: int) -> pxr.Gf.Matrix4f | None:
    """Get the local transform of a joint body connection.

    Returns ``Gf.Matrix4f`` (single precision) because the USD joint
    attributes ``localPos`` and ``localRot`` are stored as ``Vec3f`` /
    ``Quatf``.  Callers that need double precision should promote the
    result via ``Gf.Matrix4d(local_transform)``.

    Args:
        joint: The USD physics joint.
        bodyIndex: Body index (0 or 1) to read the local transform from.

    Returns:
        The local transform matrix (single precision), or None if attributes are missing.

    Raises:
        ValueError: If ``bodyIndex`` is not 0 or 1.

    Example:

    .. code-block:: python

        local_transform = GetJointLocalTransform(UsdPhysics.Joint(joint_prim), 0)

    """
    if bodyIndex not in (0, 1):
        raise ValueError(f"bodyIndex must be 0 or 1, got {bodyIndex}")
    translate_attr = joint.GetLocalPos0Attr() if bodyIndex == 0 else joint.GetLocalPos1Attr()
    rotate_attr = joint.GetLocalRot0Attr() if bodyIndex == 0 else joint.GetLocalRot1Attr()
    if not translate_attr or not rotate_attr:
        return None
    translate = translate_attr.Get()
    rotate = rotate_attr.Get()
    if translate is None or rotate is None:
        return None
    local_transform = pxr.Gf.Matrix4f()
    local_transform.SetTranslate(translate)
    local_transform.SetRotateOnly(rotate)
    return local_transform


def GetJointPose(robot_prim: pxr.Usd.Prim, joint_prim: pxr.Usd.Prim) -> pxr.Gf.Matrix4d | None:
    """Get the pose of a joint in the robot's coordinate system.

    The joint frame is the joint's local frame on body0 (``localPos0`` / ``localRot0``) composed with
    body0's world transform. When body0 is not set, body1 and its local frame are used instead. Joints
    excluded from the articulation are handled like any other joint.

    Args:
        robot_prim: The USD prim representing the robot.
        joint_prim: The USD prim representing the joint.

    Returns:
        The joint's pose matrix in robot coordinates, or None if pose cannot be computed.

    Example:

    .. code-block:: python

        joint_pose = GetJointPose(robot_prim, joint_prim)

    """
    robot_transform = pxr.Gf.Matrix4d(_get_world_transform_matrix(robot_prim))
    joint = pxr.UsdPhysics.Joint(joint_prim)
    if not joint:
        return None

    stage = joint_prim.GetStage()
    inverse_robot = robot_transform.GetInverse()

    for body_index in (0, 1):
        body_path = _get_joint_body_target(joint, body_index)
        if not body_path:
            continue
        body_prim = stage.GetPrimAtPath(body_path)
        if not body_prim:
            continue
        local_transform = GetJointLocalTransform(joint, body_index)
        if not local_transform:
            continue
        local_d = pxr.Gf.Matrix4d(local_transform)
        body_pose = pxr.Gf.Matrix4d(_get_world_transform_matrix(body_prim))
        # USD matrices act on row vectors, so a frame local to the body is composed as local * body.
        return local_d * body_pose * inverse_robot

    return None


def GetLinksFromJoint(root: RobotLinkNode, joint_prim: pxr.Usd.Prim) -> tuple[list[pxr.Usd.Prim], list[pxr.Usd.Prim]]:
    """Return links before and after a joint in the kinematic chain.

    The joint splits the tree in two. The links after the joint are the joint's child link followed by its
    descendants in depth-first order. The links before the joint are every other link: the joint's parent
    link, the parent link's other branches, then each ancestor link followed by its other branches.

    Args:
        root: The root node of the robot link tree.
        joint_prim: The joint prim to find in the tree.

    Returns:
        Lists of links (before_joint, after_joint). Both are empty when no node is attached by the joint.

    Example:

    .. code-block:: python

        before_links, after_links = GetLinksFromJoint(root_node, joint_prim)

    """

    def find_node_with_joint(node: RobotLinkNode, target_joint: pxr.Usd.Prim) -> RobotLinkNode:
        """Find the node that references the target joint as its parent joint.

        Args:
            node: The node to search.
            target_joint: The joint prim to match.

        Returns:
            The matching node, or None if not found.

        """
        if node._joint_to_parent == target_joint:
            return node
        for child in node.children:
            result = find_node_with_joint(child, target_joint)
            if result:
                return result
        return None

    def collect_forward_links(node: RobotLinkNode) -> list[pxr.Usd.Prim]:
        """Collect links in the forward direction from a node.

        Args:
            node: The node to collect links from.

        Returns:
            List of link prims in the forward direction.

        """
        links = [node.prim]
        for child in node.children:
            links.extend(collect_forward_links(child))
        return links

    def collect_backward_links(node: RobotLinkNode, excluded: list[pxr.Usd.Prim]) -> list[pxr.Usd.Prim]:
        """Collect the links outside the subtree of a node.

        Args:
            node: The node whose subtree is skipped.
            excluded: Links that are never collected, such as the node's subtree.

        Returns:
            List of link prims, walking up from the node's parent.

        """
        links: list[pxr.Usd.Prim] = []
        previous = node
        current = node.parent
        while current:
            links.append(current.prim)
            for child in current.children:
                if child is previous or child.prim in links or child.prim in excluded:
                    continue
                links += [link for link in collect_forward_links(child) if link not in links and link not in excluded]
            previous = current
            current = current.parent
        return links

    # Find the node that has our target joint as _joint_to_parent
    node_after_joint = find_node_with_joint(root, joint_prim)
    if not node_after_joint:
        return [], []

    # Get links after the joint (including the link after the joint)
    forward_links = collect_forward_links(node_after_joint)

    # Get links before the joint (including the link before the joint)
    backward_links = collect_backward_links(node_after_joint, forward_links)

    return backward_links, forward_links


def _collect_sub_robot_kinematics(
    robot_link_prim: pxr.Usd.Prim,
) -> tuple[list[pxr.Usd.Prim], list[pxr.Usd.Prim]]:
    """Collect link and joint prims inside every sub-robot subtree.

    The parent robot's ``robotLinks`` / ``robotJoints`` relationships
    intentionally exclude sub-robot internals so the articulation graph
    is well defined (see ``PopulateRobotSchemaFromArticulation``). The
    kinematic tree, however, needs every link and joint reachable from
    the parent so forward-kinematics propagation can move sub-robot
    components (for example, a gripper attached at a wrist link) along
    with the rest of the assembly.

    For each sub-robot, this function prefers prims carrying the schema
    APIs (``IsaacRobotLinkAPI`` / ``IsaacRobotJointAPI``). It falls back
    to bare ``UsdPhysicsRigidBodyAPI`` / ``UsdPhysicsJoint`` prims **only
    when the sub-robot has none of the corresponding tagged prims**, so
    that unrelated rigid bodies under a properly authored sub-robot (for
    example sensor housings or decorative props) are not added to the
    kinematic tree.

    Args:
        robot_link_prim: The root prim of the parent robot.

    Returns:
        Tuple of (sub_robot_links, sub_robot_joints) discovered under any
        descendant prim carrying ``IsaacRobotAPI``.

    """
    sub_links: list[pxr.Usd.Prim] = []
    sub_joints: list[pxr.Usd.Prim] = []
    seen_links: set[pxr.Sdf.Path] = set()
    seen_joints: set[pxr.Sdf.Path] = set()

    # Pre-compute every sub-robot root so a single ``PrimRange`` over the
    # parent suffices: when we encounter a sub-robot root we record the
    # subtree it owns and skip re-descending into nested sub-robots that
    # have already been processed.
    root_path = robot_link_prim.GetPath()
    sub_robot_roots: list[pxr.Usd.Prim] = []
    for child in pxr.Usd.PrimRange(robot_link_prim):
        if child.GetPath() == root_path:
            continue
        if child.HasAPI(Classes.ROBOT_API.value):
            sub_robot_roots.append(child)

    for sub_root in sub_robot_roots:
        tagged_links: list[pxr.Usd.Prim] = []
        tagged_joints: list[pxr.Usd.Prim] = []
        rigid_bodies: list[pxr.Usd.Prim] = []
        raw_joints: list[pxr.Usd.Prim] = []

        for sub_prim in pxr.Usd.PrimRange(sub_root):
            if sub_prim.HasAPI(Classes.LINK_API.value):
                tagged_links.append(sub_prim)
            elif sub_prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                rigid_bodies.append(sub_prim)

            if sub_prim.HasAPI(Classes.JOINT_API.value):
                tagged_joints.append(sub_prim)
            elif sub_prim.IsA(pxr.UsdPhysics.Joint):
                raw_joints.append(sub_prim)

        # Prefer schema-tagged prims; only fall back to raw physics types
        # when the sub-robot has none of the tagged variety.
        link_candidates = tagged_links if tagged_links else rigid_bodies
        joint_candidates = tagged_joints if tagged_joints else raw_joints

        for lnk in link_candidates:
            lnk_path = lnk.GetPath()
            if lnk_path in seen_links:
                continue
            sub_links.append(lnk)
            seen_links.add(lnk_path)

        for jnt in joint_candidates:
            jnt_path = jnt.GetPath()
            if jnt_path in seen_joints:
                continue
            joint = pxr.UsdPhysics.Joint(jnt)
            excl = joint.GetExcludeFromArticulationAttr() if joint else None
            if excl and excl.Get():
                continue
            sub_joints.append(jnt)
            seen_joints.add(jnt_path)
    return sub_links, sub_joints


def GenerateRobotLinkTree(stage: pxr.Usd.Stage, robot_link_prim: pxr.Usd.Prim = None) -> RobotLinkNode | None:
    """Generate a tree structure of robot links using an iterative approach.

    The tree spans every rigid body reachable through joint connectivity
    from the parent robot, including bodies inside nested sub-robots
    (for example a gripper variant attached at a wrist link).  Sub-robot
    internals are excluded from the parent's articulation schema
    relationships by design, but the kinematic tree must include them so
    forward-kinematics propagation moves the entire assembly together.

    Each link appears once. The first robot link is the root; a joint whose other body is already in the
    tree (a loop-closing joint) or is not a robot link adds no node.

    Args:
        stage: The USD stage containing the robot.
        robot_link_prim: The root prim of the robot.

    Returns:
        The root node of the generated tree, or None if ``stage`` or ``robot_link_prim`` is invalid or no
        links are found.

    Example:

    .. code-block:: python

        tree_root = GenerateRobotLinkTree(stage, robot_root_prim)

    """
    if not stage or not robot_link_prim:
        return None
    all_links = GetAllRobotLinks(stage, robot_link_prim)
    all_joints = GetAllRobotJoints(stage, robot_link_prim)

    # Augment with rigid bodies and joints from sub-robot subtrees so FK
    # propagation reaches every body in the assembly.  See
    # ``_collect_sub_robot_kinematics`` for the rationale.
    sub_links, sub_joints = _collect_sub_robot_kinematics(robot_link_prim)
    existing_link_paths = {lnk.GetPath() for lnk in all_links}
    existing_joint_paths = {j.GetPath() for j in all_joints}
    for lnk in sub_links:
        if lnk.GetPath() not in existing_link_paths:
            all_links.append(lnk)
            existing_link_paths.add(lnk.GetPath())
    for j in sub_joints:
        if j.GetPath() not in existing_joint_paths:
            all_joints.append(j)
            existing_joint_paths.add(j.GetPath())

    if not all_links:
        return None
    root = RobotLinkNode(all_links[0])
    joints_per_body = [{link.GetPath(): [] for link in all_links} for _ in range(2)]

    for joint in all_joints:
        for body_index in (0, 1):
            body = GetJointBodyRelationship(joint, body_index)
            if body and body in joints_per_body[body_index]:
                joints_per_body[body_index][body].append(joint)

    stack = [root]
    processed_joints: set[pxr.Sdf.Path] = set()
    tree_links: set[pxr.Sdf.Path] = {root.path}
    while stack:
        current = stack.pop()
        for i in range(2):
            for joint in joints_per_body[i].get(current.path, []):
                if joint.GetPath() in processed_joints:
                    continue
                processed_joints.add(joint.GetPath())
                # The other body of the joint (index 1 - i) is the child link in a parent-to-child traversal.
                child_path = GetJointBodyRelationship(joint, 1 - i)
                if not child_path or child_path in tree_links or child_path not in joints_per_body[0]:
                    continue
                tree_links.add(child_path)
                child = RobotLinkNode(stage.GetPrimAtPath(child_path), current, joint)
                current._joints.append(joint)
                current.add_child(child)
                stack.append(child)

    return root


def _detect_sites_for_link(link_prim: pxr.Usd.Prim) -> list[pxr.Usd.Prim]:
    """Detect child Xforms with no children under a link prim that qualify as sites.

    Args:
        link_prim: The link prim to scan for sites.

    Returns:
        List of child prims that qualify as sites.

    """
    if not link_prim or not link_prim.IsValid():
        return []

    sites: list[pxr.Usd.Prim] = []
    instance_proxy_predicate = pxr.Usd.TraverseInstanceProxies()
    for child in link_prim.GetFilteredChildren(instance_proxy_predicate):
        # Instance proxies cannot be edited, so SiteAPI cannot be applied to them.
        if child.IsInstanceProxy():
            continue
        # Check if it's an Xform with no children (including instance proxies)
        if not child.IsA(pxr.UsdGeom.Xform):
            continue
        # Named poses are Xforms too, but are not sites.
        if child.GetTypeName() == Classes.NAMED_POSE.value:
            continue
        if child.GetFilteredChildren(instance_proxy_predicate):
            continue
        # Skip if already has SiteAPI or ReferencePointAPI
        if child.HasAPI(Classes.SITE_API.value):
            continue
        if _has_reference_point_api(child):
            continue
        # Skip if it has other meaningful APIs (rigid body, joint, robot schema, etc.)
        if child.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            continue
        if any(child.HasAPI(api) for api in (Classes.LINK_API.value, Classes.JOINT_API.value, Classes.ROBOT_API.value)):
            continue
        if child.IsA(pxr.UsdPhysics.Joint):
            continue
        sites.append(child)
    return sites


def _discover_articulation_graph(
    stage: pxr.Usd.Stage,
    robot_prim: pxr.Usd.Prim,
    articulation_prim: pxr.Usd.Prim | None = None,
    *,
    detect_sites: bool = False,
    root_link_override: pxr.Usd.Prim | None = None,
    traversal: str = "dfs",
) -> tuple[
    pxr.Usd.Prim | None,
    pxr.Usd.Prim | None,
    list[pxr.Usd.Prim],
    list[pxr.Usd.Prim],
    dict[str, list[pxr.Usd.Prim]],
    set[str],
]:
    """Discover links, joints, and sites via articulation joint-graph traversal.

    Builds a body-to-joints adjacency map from the articulation, resolves the
    kinematic root link, and walks the graph from that root.  During traversal
    LinkAPI, JointAPI, and (optionally) SiteAPI schemas are applied to
    discovered prims.  Sub-robot boundaries are respected: prims owned by a
    nested RobotAPI are collapsed into a single entry.

    Args:
        stage: Stage containing the robot articulation.
        robot_prim: Prim that already has the RobotAPI applied.
        articulation_prim: Optional prim that owns the PhysicsArticulationRootAPI.
            Defaults to ``robot_prim`` when omitted.
        detect_sites: If True, detect childless Xforms under each link and
            apply SiteAPI.
        root_link_override: When provided, use this prim as the traversal root
            instead of auto-detecting from the articulation.  Ignored when
            the prim is invalid or has no rigid body / joint connections.
        traversal: Traversal strategy. ``"dfs"`` (default) walks each branch
            to its tip before backtracking, producing link/joint ordering that
            follows the kinematic chain depth-first.  ``"bfs"`` walks the
            articulation breadth-first.

    Returns:
        Tuple of ``(root_link, root_joint, ordered_links, ordered_joints,
        sites_by_link, sub_robot_paths)``.

        * ``ordered_links`` -- link prims in traversal discovery order (no sites).
        * ``ordered_joints`` -- joint prims in traversal discovery order.
        * ``sites_by_link`` -- mapping from link path string to the list of
          detected site prims under that link.
        * ``sub_robot_paths`` -- set of sub-robot prim path strings.

    Raises:
        ValueError: If ``traversal`` is not ``"dfs"`` or ``"bfs"``.

    """
    traversal_normalized = (traversal or "dfs").lower()
    if traversal_normalized not in ("dfs", "bfs"):
        raise ValueError(f"Invalid traversal strategy: {traversal!r}. Expected 'dfs' or 'bfs'.")
    robot_path_str = str(robot_prim.GetPath())
    # Sub-robot paths in prim order, so that the unreachable sub-robots appended below keep a stable order.
    ordered_sub_robot_paths = [
        str(child.GetPath())
        for child in pxr.Usd.PrimRange(robot_prim)
        if str(child.GetPath()) != robot_path_str and child.HasAPI(Classes.ROBOT_API.value)
    ]
    sub_robot_paths: set[str] = set(ordered_sub_robot_paths)

    def _under_sub_robot(path_str: str) -> bool:
        return any(path_str == sp or path_str.startswith(sp + "/") for sp in sub_robot_paths)

    def _owning_sub_robot(path_str: str | None) -> str | None:
        if not path_str:
            return None
        # Pick the deepest enclosing sub-robot to handle nested cases.
        best: str | None = None
        for sp in sub_robot_paths:
            if path_str == sp or path_str.startswith(sp + "/"):
                if best is None or len(sp) > len(best):
                    best = sp
        return best

    # The search skips sub-robots, whose articulation roots belong to them. An articulation prim that is or is
    # inside a sub-robot belongs to that robot too, so the robot's own root is searched for instead.
    search_start = articulation_prim
    if not search_start or not search_start.IsValid() or _under_sub_robot(str(search_start.GetPath())):
        search_start = robot_prim
    articulation_root = _find_articulation_root(search_start, sub_robot_paths)
    if articulation_root is None:
        # Fallback: assets without an explicit ArticulationRootAPI (rigid-body-only
        # vehicles/drones, instanceable/class composition, or authoring mistakes)
        # get `robot_prim` as a synthetic articulation root. BFS still yields an
        # empty chain when no joints connect, but the `Usd.PrimRange` sweep in
        # `PopulateRobotSchemaFromArticulation` / `RecalculateRobotSchema` picks up
        # joints and rigid bodies from the raw USD state so `robotLinks` /
        # `robotJoints` are populated.
        articulation_root = robot_prim

    # Joints whose two bodies are both fully inside (the same or different)
    # sub-robots are not part of the parent robot's articulation. Every other
    # joint -- including a joint authored anywhere whose two bodies span the
    # parent/sub-robot boundary -- is included so traversal can discover the
    # sub-robot at the boundary edge.
    def _is_parent_articulation_joint(joint_prim: pxr.Usd.Prim) -> bool:
        b0 = _path_key(GetJointBodyRelationship(joint_prim, 0))
        b1 = _path_key(GetJointBodyRelationship(joint_prim, 1))
        scopes = [_owning_sub_robot(b) for b in (b0, b1) if b]
        return any(scope is None for scope in scopes)

    articulation_joints = [
        prim
        for prim in pxr.Usd.PrimRange(robot_prim)
        if prim.IsA(pxr.UsdPhysics.Joint) and _is_parent_articulation_joint(prim)
    ]

    root_link = articulation_root
    root_joint: pxr.Usd.Prim | None = None
    if articulation_root.IsA(pxr.UsdPhysics.Joint):
        root_joint = articulation_root
        candidate_path = GetJointBodyRelationship(root_joint, 0) or GetJointBodyRelationship(root_joint, 1)
        if candidate_path:
            root_link = stage.GetPrimAtPath(candidate_path)
    if not root_link:
        return None, root_joint, [], [], {}, sub_robot_paths

    root_link_key = str(root_link.GetPath())

    body_to_joints: dict[str, list[tuple[pxr.Usd.Prim, int]]] = {}
    for joint_prim in articulation_joints:
        for body_index in (0, 1):
            body_path = GetJointBodyRelationship(joint_prim, body_index)
            key = _path_key(body_path)
            if not key:
                continue
            body_to_joints.setdefault(key, []).append((joint_prim, body_index))
            if not root_joint and root_link_key and key == root_link_key:
                root_joint = joint_prim

    # Resolve root_link: explicit override > auto-detect via scoring
    if root_link_override is not None and root_link_override.IsValid():
        override_key = str(root_link_override.GetPath())
        if override_key in body_to_joints or root_link_override.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            root_link = root_link_override
            root_link_key = override_key
    elif root_link and not root_link.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
        # Articulation root is a grouping Xform — score each rigid body by net
        # "parentness": +1 per body0 appearance, −1 per body1.  Ties broken by
        # path depth (shallower = closer to articulation root prim).
        body_scores: dict[str, int] = dict.fromkeys(body_to_joints, 0)
        for jp in articulation_joints:
            b0 = _path_key(GetJointBodyRelationship(jp, 0))
            b1 = _path_key(GetJointBodyRelationship(jp, 1))
            if b0 and b0 in body_scores:
                body_scores[b0] += 1
            if b1 and b1 in body_scores:
                body_scores[b1] -= 1

        best_path: str | None = None
        best_score = None
        best_depth = None
        for body_path, score in body_scores.items():
            if _under_sub_robot(body_path):
                continue
            candidate = stage.GetPrimAtPath(body_path)
            if not candidate or not candidate.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                continue
            depth = body_path.count("/")
            if best_score is None or score > best_score or (score == best_score and depth < best_depth):
                best_path = body_path
                best_score = score
                best_depth = depth

        if best_path is not None:
            root_link = stage.GetPrimAtPath(best_path)
            root_link_key = best_path

    # Walk the articulation from root_link through joints
    use_dfs = traversal_normalized == "dfs"
    frontier: deque[pxr.Usd.Prim] = deque()
    visited_links: set[str] = set()
    visited_joints: set[str] = set()
    ordered_links: list[pxr.Usd.Prim] = []
    ordered_joints: list[pxr.Usd.Prim] = []
    sites_by_link: dict[str, list[pxr.Usd.Prim]] = {}

    if root_joint:
        ordered_joints.append(root_joint)
        visited_joints.add(str(root_joint.GetPath()))
        ApplyJointAPI(root_joint)

    if root_link:
        frontier.append(root_link)

    while frontier:
        # DFS pops the most recently pushed node (stack); BFS pops the oldest (queue).
        link_prim = frontier.pop() if use_dfs else frontier.popleft()
        if not link_prim:
            continue
        link_key = str(link_prim.GetPath())
        if link_key in visited_links:
            continue
        visited_links.add(link_key)

        has_rb = link_prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
        if has_rb:
            ApplyLinkAPI(link_prim)
            ordered_links.append(link_prim)

            if detect_sites:
                link_sites = _detect_sites_for_link(link_prim)
                for site in link_sites:
                    ApplySiteAPI(site)
                if link_sites:
                    sites_by_link[link_key] = link_sites

        # Collect the next link to descend into per joint connection. For DFS
        # we reverse the neighbour order so the first child by adjacency is
        # visited first once it is popped off the stack.
        neighbours: list[pxr.Usd.Prim] = []
        for joint_prim, body_index in body_to_joints.get(link_key, []):
            joint_key = str(joint_prim.GetPath())
            if joint_key not in visited_joints:
                ApplyJointAPI(joint_prim)
                ordered_joints.append(joint_prim)
                visited_joints.add(joint_key)

            other_index = 1 - body_index
            other_path = GetJointBodyRelationship(joint_prim, other_index)
            if not other_path:
                continue
            other_key = str(other_path)

            # Crossing into a sub-robot: register the sub-robot prim at the
            # first discovery point (in both link and joint order) instead of
            # descending into its internals.
            owning_sub = _owning_sub_robot(other_key)
            if owning_sub is not None:
                if owning_sub not in visited_links:
                    visited_links.add(owning_sub)
                    sub_prim = stage.GetPrimAtPath(owning_sub)
                    if sub_prim:
                        ordered_links.append(sub_prim)
                        ordered_joints.append(sub_prim)
                continue

            if other_key in visited_links:
                continue
            other_prim = stage.GetPrimAtPath(other_path)
            if other_prim:
                neighbours.append(other_prim)

        if use_dfs:
            for neighbour in reversed(neighbours):
                frontier.append(neighbour)
        else:
            frontier.extend(neighbours)

    # Recover joints and rigid bodies from disconnected components. Converters
    # can collapse a fixed joint into a non-rigid Xform while leaving a
    # downstream joint targeted at that frame. The primary walk cannot reach
    # that component, but its joint endpoints remain valid robot links.
    for joint_prim in articulation_joints:
        joint_key = str(joint_prim.GetPath())
        if joint_key in visited_joints:
            continue

        ApplyJointAPI(joint_prim)
        if not joint_prim.HasAPI(Classes.JOINT_API.value):
            continue
        ordered_joints.append(joint_prim)
        visited_joints.add(joint_key)

        for body_index in (0, 1):
            body_path = GetJointBodyRelationship(joint_prim, body_index)
            if not body_path:
                continue
            body_key = str(body_path)

            owning_sub = _owning_sub_robot(body_key)
            if owning_sub is not None:
                if owning_sub not in visited_links:
                    visited_links.add(owning_sub)
                    sub_prim = stage.GetPrimAtPath(owning_sub)
                    if sub_prim:
                        ordered_links.append(sub_prim)
                        ordered_joints.append(sub_prim)
                continue

            if body_key in visited_links:
                continue
            body_prim = stage.GetPrimAtPath(body_path)
            if not body_prim or not body_prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                continue

            ApplyLinkAPI(body_prim)
            if not body_prim.HasAPI(Classes.LINK_API.value):
                continue
            visited_links.add(body_key)
            ordered_links.append(body_prim)

            if detect_sites:
                link_sites = _detect_sites_for_link(body_prim)
                for site in link_sites:
                    ApplySiteAPI(site)
                if link_sites:
                    sites_by_link[body_key] = link_sites

    # Sub-robots that are not reachable through any boundary joint (e.g. stage
    # layout-only attachments) are still surfaced, but at the end of the list.
    for sp in ordered_sub_robot_paths:
        if sp not in visited_links:
            sub_prim = stage.GetPrimAtPath(sp)
            if sub_prim:
                ordered_links.append(sub_prim)
                ordered_joints.append(sub_prim)
                visited_links.add(sp)

    return root_link, root_joint, ordered_links, ordered_joints, sites_by_link, sub_robot_paths


def PopulateRobotSchemaFromArticulation(
    stage: pxr.Usd.Stage,
    robot_prim: pxr.Usd.Prim,
    articulation_prim: pxr.Usd.Prim | None = None,
    *,
    detect_sites: bool = False,
    sites_last: bool = False,
    traversal: str = "dfs",
) -> tuple[pxr.Usd.Prim | None, pxr.Usd.Prim | None]:
    """Populate robot schema relationships using a PhysicsArticulation traversal.

    Discovers the articulation root link and root joint, walks all connected rigid bodies through
    their joints, applies the LinkAPI and JointAPI schemas, and updates the robot relationships
    with the ordered lists of discovered prims.

    Args:
        stage: Stage containing the robot articulation.
        robot_prim: Prim that already has the RobotAPI applied.
        articulation_prim: Optional prim that owns the PhysicsArticulationRootAPI. Defaults
            to ``robot_prim`` when omitted.
        detect_sites: If True, detect and apply SiteAPI to child Xforms with no children
            under each link as it's processed.
        sites_last: If False (default), sites are added immediately after their parent link
            in the robotLinks list. If True, all sites are added at the end of the list
            in their order of appearance.
        traversal: Traversal strategy passed to the articulation walker.
            ``"dfs"`` (default) walks each branch to its tip before backtracking;
            ``"bfs"`` walks breadth-first.

    Returns:
        The detected root link prim and root joint prim as a two-element tuple.

    Raises:
        ValueError: If the stage or robot prim is invalid, or if ``traversal`` is
            not ``"dfs"`` or ``"bfs"``.

    Example:

    .. code-block:: python

        >>> stage = omni.usd.get_context().get_stage()
        >>> robot = stage.GetPrimAtPath("/World/MyRobot")
        >>> root_link, root_joint = PopulateRobotSchemaFromArticulation(stage, robot, robot)

    """
    if not stage:
        raise ValueError("Stage is invalid.")
    if not robot_prim:
        raise ValueError("Robot prim is invalid.")

    root_link, root_joint, ordered_links, ordered_joints, sites_by_link, _ = _discover_articulation_graph(
        stage,
        robot_prim,
        articulation_prim,
        detect_sites=detect_sites,
        traversal=traversal,
    )

    # Fallback sweep for assets where articulation-graph traversal yields no
    # joints (rigid-body-only drones/vehicles with `PhysxVehicleAPI`, or
    # instanceable / class-prim composition cases where BFS can't walk the
    # kinematic chain). Enumerate `robot_prim`'s PrimRange and apply
    # `JointAPI` / `LinkAPI` directly so the relationships are populated from
    # the raw USD state. `IsaacRobotAPI` is applied unconditionally elsewhere:
    # it is a catalog-entry marker (`collision_detector`,
    # `robot_setup.assembler`, `robot.poser` identify robot prims via
    # `HasAPI(ROBOT_API)`), not an articulation marker.
    if not ordered_joints:
        visited_joints = {str(p.GetPath()) for p in ordered_joints}
        for prim in pxr.Usd.PrimRange(robot_prim):
            if prim.IsA(pxr.UsdPhysics.Joint):
                ApplyJointAPI(prim)
                # Defensive: `Apply` is ordinarily idempotent, but guard
                # against composition cases where it silently no-ops (e.g.
                # instance masters where schemas do not propagate to proxies).
                if not prim.HasAPI(Classes.JOINT_API.value):
                    continue
                key = str(prim.GetPath())
                if key in visited_joints:
                    continue
                ordered_joints.append(prim)
                visited_joints.add(key)
    if not ordered_links or not ordered_joints:
        visited_links = {str(p.GetPath()) for p in ordered_links}
        for prim in pxr.Usd.PrimRange(robot_prim):
            if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                ApplyLinkAPI(prim)
                key = str(prim.GetPath())
                if key in visited_links:
                    continue
                ordered_links.append(prim)
                visited_links.add(key)

    # Merge sites into the link list according to sites_last policy
    final_ordered_links: list[pxr.Usd.Prim] = []
    deferred_sites: list[pxr.Usd.Prim] = []
    for link_prim in ordered_links:
        final_ordered_links.append(link_prim)
        link_sites = sites_by_link.get(str(link_prim.GetPath()), [])
        if link_sites:
            if sites_last:
                deferred_sites.extend(link_sites)
            else:
                final_ordered_links.extend(link_sites)
    if deferred_sites:
        final_ordered_links.extend(deferred_sites)

    final_link_targets = [
        prim.GetPath()
        for prim in final_ordered_links
        if prim.HasAPI(Classes.LINK_API.value)
        or prim.HasAPI(Classes.SITE_API.value)
        or prim.HasAPI(Classes.ROBOT_API.value)
    ]
    final_joint_targets = [
        prim.GetPath()
        for prim in ordered_joints
        if prim.HasAPI(Classes.JOINT_API.value) or prim.HasAPI(Classes.ROBOT_API.value)
    ]

    _set_targets_as_prepend(
        robot_prim.CreateRelationship(Relations.ROBOT_LINKS.name, custom=True),
        final_link_targets,
    )
    _set_targets_as_prepend(
        robot_prim.CreateRelationship(Relations.ROBOT_JOINTS.name, custom=True),
        final_joint_targets,
    )

    return root_link, root_joint


def _set_targets_as_prepend(rel: pxr.Usd.Relationship, targets: list[pxr.Sdf.Path]) -> None:
    """Replace the relationship's targets with ``targets`` written as a prepend list.

    Robot relationships are authored as prepend list ops (rather than explicit)
    so that opinions in stronger layers compose with -- instead of replacing --
    the schema-authored targets. ``Usd.Relationship.SetTargets`` writes
    ``explicitItems``, which would shadow any downstream additions, so we
    rebuild the prepend list manually.

    Args:
        rel: Relationship whose targets to rewrite.
        targets: Ordered list of paths to author into ``prependedItems``.

    """
    rel.ClearTargets(removeSpec=False)
    for target in reversed(targets):
        rel.AddTarget(target, position=pxr.Usd.ListPositionFrontOfPrependList)


def _find_robot_api_layer(
    robot_prim: pxr.Usd.Prim,
) -> tuple[pxr.Sdf.Layer, pxr.Sdf.Path] | None:
    """Return the strongest layer authoring ``IsaacRobotAPI`` and the in-layer prim path.

    Walks the prim stack (strongest-first) and returns the first
    ``(layer, prim_path_in_layer)`` whose ``apiSchemas`` metadata lists the
    ``IsaacRobotAPI`` token. The in-layer path can differ from the host-stage
    path when the layer is reached through a reference (the stage may see the
    prim at e.g. ``/World/MyRobot`` while the layer authors it at ``/ur10e``).

    Args:
        robot_prim: Prim that currently has RobotAPI applied.

    Returns:
        ``(layer, in_layer_path)`` or ``None`` when no layer authors
        ``IsaacRobotAPI`` for this prim.

    """
    if not robot_prim or not robot_prim.IsValid():
        return None

    robot_api_token = Classes.ROBOT_API.value
    for prim_spec in robot_prim.GetPrimStack():
        api_schemas = prim_spec.GetInfo("apiSchemas") if prim_spec.HasInfo("apiSchemas") else None
        if not api_schemas:
            continue
        items = (
            list(api_schemas.prependedItems)
            + list(api_schemas.appendedItems)
            + list(api_schemas.explicitItems)
            + list(api_schemas.addedItems)
        )
        if robot_api_token in items:
            return prim_spec.layer, prim_spec.path
    return None


def _build_in_layer_path_translator(
    host_prim_path: pxr.Sdf.Path,
    in_layer_prim_path: pxr.Sdf.Path,
) -> Callable[[pxr.Sdf.Path], pxr.Sdf.Path]:
    """Return a function that maps host-stage paths under ``host_prim_path`` to the layer namespace.

    Used to translate target paths (e.g. ``/World/MyRobot/base_link``) that
    were collected via the host stage into the layer's own namespace
    (e.g. ``/ur10e/base_link``) before they are authored on a referenced
    layer's prim spec. Paths that don't sit under ``host_prim_path`` are
    returned unchanged -- those are external references already in their own
    namespace.

    Args:
        host_prim_path: Robot prim path as seen on the host stage.
        in_layer_prim_path: Robot prim path as authored inside the target layer.

    Returns:
        A translator callable.

    """
    host_str = str(host_prim_path)
    in_layer_str = str(in_layer_prim_path)

    def _translate(path: pxr.Sdf.Path) -> pxr.Sdf.Path:
        path_str = str(path)
        if path_str == host_str:
            return pxr.Sdf.Path(in_layer_str)
        prefix = host_str + "/"
        if path_str.startswith(prefix):
            return pxr.Sdf.Path(in_layer_str + "/" + path_str[len(prefix) :])
        return path

    return _translate


def _compose_target_list_editors(list_editors: list[Any]) -> list[pxr.Sdf.Path]:
    """Compose per-layer target list editors weakest-first into a flat path list.

    Accepts ``SdfTargetsProxy`` (from ``rel_spec.targetPathList``) or any
    object with ``prependedItems``/``appendedItems``/``deletedItems``/
    ``explicitItems``/``orderedItems`` sequences and an ``IsExplicit`` method
    or ``isExplicit`` attribute. Replays the list ops in the standard USD
    weakest-to-strongest order so the result matches what composition would
    produce for that subset of layers.

    Args:
        list_editors: List editors ordered from **weakest** to **strongest**.

    Returns:
        Composed ordered list of unique paths.

    """

    def _is_explicit(editor: Any) -> bool:
        is_explicit_attr = getattr(editor, "isExplicit", None)
        if callable(is_explicit_attr):
            return bool(is_explicit_attr())
        if is_explicit_attr is not None:
            return bool(is_explicit_attr)
        method = getattr(editor, "IsExplicit", None)
        return bool(method()) if callable(method) else False

    def _items(editor: Any, attr: str) -> list[pxr.Sdf.Path]:
        seq = getattr(editor, attr, None)
        return [pxr.Sdf.Path(p) for p in seq] if seq else []

    result: list[pxr.Sdf.Path] = []
    for editor in list_editors:
        if editor is None:
            continue
        if _is_explicit(editor):
            result = _items(editor, "explicitItems")
            continue

        deleted = set(_items(editor, "deletedItems"))
        if deleted:
            result = [p for p in result if p not in deleted]

        prepended = _items(editor, "prependedItems")
        if prepended:
            prepended_set = set(prepended)
            tail = [p for p in result if p not in prepended_set]
            result = prepended + tail

        appended = _items(editor, "appendedItems")
        if appended:
            appended_set = set(appended)
            head = [p for p in result if p not in appended_set]
            result = head + appended

        ordered = _items(editor, "orderedItems")
        if ordered:
            ordered_set = set(ordered)
            remainder = [p for p in result if p not in ordered_set]
            result = [p for p in ordered if p in ordered_set] + remainder
    return result


def _layer_target_editors_for_relationship(
    robot_prim: pxr.Usd.Prim,
    rel_name: str,
) -> list[tuple[pxr.Sdf.Layer, Any]]:
    """Return ``(layer, target_list_editor)`` pairs for ``rel_name`` strongest-first.

    Only layers that author a relationship spec are included. The editor is
    the per-layer ``targetPathList`` (``SdfTargetsProxy``) as authored on
    that layer -- not a composed view.

    Args:
        robot_prim: Prim hosting the relationship.
        rel_name: Relationship name.

    Returns:
        Ordered list of ``(layer, target_list_editor)`` strongest-first.

    """
    pairs: list[tuple[pxr.Sdf.Layer, Any]] = []
    for prim_spec in robot_prim.GetPrimStack():
        rel_spec = prim_spec.relationships.get(rel_name)
        if rel_spec is None:
            continue
        pairs.append((prim_spec.layer, rel_spec.targetPathList))
    return pairs


def _author_cross_layer_deletes_for_robot_relationships(
    stage: pxr.Usd.Stage,
    robot_prim: pxr.Usd.Prim,
) -> None:
    """Suppress other-layer contributions to the robot relationships.

    For each of ``robotLinks`` and ``robotJoints``, computes what every layer
    in the prim stack *other than* the stage's current edit target contributes
    via composition. Any contributed target that is not in the edit target's
    own prepended list is added to that same edit-target spec's
    ``deletedItems`` so composition no longer surfaces it.

    Used after a force-update populate to make the edit-target layer the
    single source of truth for the post-update state.

    Args:
        stage: Stage that owns ``robot_prim``.
        robot_prim: Prim with ``IsaacRobotAPI`` applied.

    """
    edit_layer = stage.GetEditTarget().GetLayer()
    if edit_layer is None:
        return

    for rel_name in (Relations.ROBOT_LINKS.name, Relations.ROBOT_JOINTS.name):
        rel = robot_prim.GetRelationship(rel_name)
        if not rel:
            continue

        editors = _layer_target_editors_for_relationship(robot_prim, rel_name)
        edit_target_editor = next((editor for (layer, editor) in editors if layer == edit_layer), None)
        if edit_target_editor is None:
            # Force update should have authored a spec; if not, nothing to do.
            continue

        local_prepended = {pxr.Sdf.Path(p) for p in (edit_target_editor.prependedItems or [])}

        baseline_editors_weakest_first = [editor for (layer, editor) in reversed(editors) if layer != edit_layer]
        baseline = _compose_target_list_editors(baseline_editors_weakest_first)

        cross_layer_only = [p for p in baseline if p not in local_prepended]
        if not cross_layer_only:
            continue

        prim_spec = pxr.Sdf.CreatePrimInLayer(edit_layer, robot_prim.GetPath())
        rel_spec = prim_spec.relationships.get(rel_name)
        if rel_spec is None:
            continue

        existing_deleted = list(rel_spec.targetPathList.deletedItems or [])
        existing_set = {pxr.Sdf.Path(p) for p in existing_deleted}
        merged_deleted = existing_deleted + [p for p in cross_layer_only if p not in existing_set]
        rel_spec.targetPathList.deletedItems[:] = merged_deleted


def SaveRobotSchemaToRobotLayer(
    stage: pxr.Usd.Stage,
    robot_prim: pxr.Usd.Prim,
    *,
    save: bool = True,
) -> pxr.Sdf.Layer | None:
    """Flush the current UI state of robotLinks/robotJoints to the robot layer.

    Rewrites the ``robotLinks`` and ``robotJoints`` relationships on the layer
    that authors ``IsaacRobotAPI`` for ``robot_prim`` so that, after
    composition with every other contributing layer, the resulting target
    lists match what ``rel.GetTargets()`` returns right now on the stage.

    The robot layer is authored as a **prepend list op** so that downstream
    layers (robot attachments, sublayer overrides, references) still compose
    additively. Two cases are handled:

      1. Targets the user wants that are not contributed by any other layer
         are authored into the robot layer's ``prependedItems``.
      2. Targets contributed by other layers that are no longer present in the
         desired list (i.e. the user removed them in the UI) are authored into
         the robot layer's ``deletedItems`` so composition subtracts them.

    Nothing is written on any layer other than the robot layer.

    Args:
        stage: Stage that owns ``robot_prim``.
        robot_prim: Prim with ``IsaacRobotAPI`` applied.
        save: When True (default), ``robot_layer.Save()`` is called once both
            relationships have been updated.

    Returns:
        The robot layer that was edited, or ``None`` when no layer could be
        identified as the RobotAPI author (no writes occur in that case).

    Raises:
        ValueError: If ``stage`` or ``robot_prim`` is invalid.

    Example:

    .. code-block:: python

        >>> SaveRobotSchemaToRobotLayer(stage, robot_prim)

    """
    if stage is None:
        raise ValueError("Stage is invalid.")
    if not robot_prim or not robot_prim.IsValid():
        raise ValueError("Robot prim is invalid.")

    found = _find_robot_api_layer(robot_prim)
    if found is None:
        logger.warning(
            "SaveRobotSchemaToRobotLayer: could not locate the layer that authors IsaacRobotAPI "
            "on %s; nothing was written.",
            robot_prim.GetPath(),
        )
        return None

    robot_layer, in_layer_prim_path = found
    if not robot_layer.permissionToEdit:
        logger.warning(
            "SaveRobotSchemaToRobotLayer: robot layer %s is not editable; nothing was written.",
            robot_layer.identifier,
        )
        return None

    translate = _build_in_layer_path_translator(robot_prim.GetPath(), in_layer_prim_path)

    for rel_name in (Relations.ROBOT_LINKS.name, Relations.ROBOT_JOINTS.name):
        rel = robot_prim.GetRelationship(rel_name)
        if not rel:
            continue

        desired = [pxr.Sdf.Path(p) for p in rel.GetTargets()]
        desired_set = set(desired)

        baseline_editors_weakest_first = [
            editor
            for (layer, editor) in reversed(_layer_target_editors_for_relationship(robot_prim, rel_name))
            if layer != robot_layer
        ]
        baseline = _compose_target_list_editors(baseline_editors_weakest_first)
        baseline_set = set(baseline)

        # Locally-owned targets are authored in the order the user sees in
        # ``desired`` (i.e. the UI's reordered view). Baseline-contributed
        # targets keep their layer-stack position -- we only drop them from
        # the prepend list, never reposition them here.
        to_prepend_host = [p for p in desired if p not in baseline_set]
        to_delete_host = [p for p in baseline if p not in desired_set]

        # The robot layer may be reached through a reference, so it lives in
        # its own namespace.  Translate every path from host-stage namespace
        # to the layer's namespace before authoring -- direct Sdf writes
        # bypass the EditTarget mapper that ``Usd.EditContext`` would use.
        to_prepend = [translate(p) for p in to_prepend_host]
        to_delete = [translate(p) for p in to_delete_host]

        prim_spec = pxr.Sdf.CreatePrimInLayer(robot_layer, in_layer_prim_path)
        rel_spec = prim_spec.relationships.get(rel_name)
        if rel_spec is None:
            rel_spec = pxr.Sdf.RelationshipSpec(prim_spec, rel_name, custom=True)

        target_list = rel_spec.targetPathList
        target_list.ClearEdits()
        if to_prepend:
            target_list.prependedItems[:] = to_prepend
        if to_delete:
            target_list.deletedItems[:] = to_delete

    if save:
        try:
            robot_layer.Save()
        except pxr.Tf.ErrorException as exc:
            logger.warning(
                "SaveRobotSchemaToRobotLayer: failed to save robot layer %s: %s",
                robot_layer.identifier,
                exc,
            )

    return robot_layer


def _migrate_joint_name_override(prim: pxr.Usd.Prim) -> None:
    """Migrate a joint-only legacy name opinion owned by the current edit target.

    Args:
        prim: Prim whose local legacy joint name is migrated.
    """
    if not prim.HasAPI(Classes.JOINT_API.value) or prim.HasAPI(Classes.LINK_API.value):
        return
    legacy = prim.GetAttribute(Attributes.NAME_OVERRIDE.name)
    if not legacy:
        return
    edit_target = prim.GetStage().GetEditTarget()
    spec = edit_target.GetPropertySpecForScenePath(legacy.GetPath())
    if not spec:
        # A referenced or weaker layer owns this property; do not alter that layer.
        return
    canonical = prim.GetAttribute(Attributes.JOINT_NAME_OVERRIDE.name)
    if not canonical or not canonical.HasAuthoredValueOpinion():
        # A declaration is not a value opinion. Do not promote composed values
        # from references or stronger layers into the edit target. Time-sampled
        # names are left untouched rather than discarding their samples.
        if spec.layer.ListTimeSamplesForPath(spec.path):
            return
        if not spec.HasDefaultValue():
            prim.RemoveProperty(Attributes.NAME_OVERRIDE.name)
            return
        value = spec.default
        if value is not None:
            prim.CreateAttribute(Attributes.JOINT_NAME_OVERRIDE.name, pxr.Sdf.ValueTypeNames.String, custom=False).Set(
                value
            )
    prim.RemoveProperty(Attributes.NAME_OVERRIDE.name)


def UpdateDeprecatedSchemas(robot_prim: pxr.Usd.Prim) -> None:
    """Update deprecated schemas under a robot prim to their replacements.

    Traverses all prims under ``robot_prim``, replaces ``IsaacReferencePointAPI``
    with ``IsaacSiteAPI`` in the apiSchemas metadata, and migrates deprecated
    per-axis DoFOffset attributes on joints that have ``IsaacJointAPI``.
    Only the ``apiSchemas`` list op that the edit target holds for each prim is
    rewritten; the replacement takes the deprecated item's place and the list op's
    other fields, such as deleted items, are kept.
    Joint-only ``isaac:nameOverride`` opinions in the current edit target are
    migrated to ``isaac:NameOverride`` and removed. An authored canonical value
    takes precedence, including an empty value. Prims also carrying ``IsaacLinkAPI``
    retain their link names. Referenced and other non-edit-target layers are not modified.

    Args:
        robot_prim: The robot prim whose subtree to scan and update.

    """
    if not robot_prim or not robot_prim.IsValid():
        return

    edit_target = robot_prim.GetStage().GetEditTarget()
    deprecated_schema = Classes.REFERENCE_POINT_API.value
    replacement_schema = Classes.SITE_API.value

    def _replace_deprecated(items: list[str]) -> list[str] | None:
        # Replace the deprecated token in place, dropping it instead when the replacement is already listed.
        if deprecated_schema not in items:
            return None
        if replacement_schema in items:
            return [item for item in items if item != deprecated_schema]
        return [replacement_schema if item == deprecated_schema else item for item in items]

    for prim in pxr.Usd.PrimRange(robot_prim):
        _migrate_joint_name_override(prim)
        prim_spec = edit_target.GetPrimSpecForScenePath(prim.GetPath())
        api_schemas = prim_spec.GetInfo("apiSchemas") if prim_spec else None
        if api_schemas:
            # Edit the list op returned by GetInfo so that its other fields, such as deleted items, are kept.
            updated = False
            for field in ("prependedItems", "appendedItems", "explicitItems", "addedItems", "orderedItems"):
                if field == "explicitItems" and not api_schemas.isExplicit:
                    continue
                replaced = _replace_deprecated(list(getattr(api_schemas, field)))
                if replaced is not None:
                    setattr(api_schemas, field, replaced)
                    updated = True
            if updated:
                prim_spec.SetInfo("apiSchemas", api_schemas)

        if prim.HasAPI(Classes.JOINT_API.value):
            UpdateDeprecatedJointDofOrder(prim)


def DetectAndApplySites(
    stage: pxr.Usd.Stage,
    robot_prim: pxr.Usd.Prim,
    *,
    sites_last: bool = False,
) -> tuple[list[pxr.Usd.Prim], dict[str, list[pxr.Usd.Prim]]]:
    """Detect child Xforms with no children under Link prims and apply SiteAPI.

    For each prim with LinkAPI, scans for child Xforms that have no children and applies the
    SiteAPI to them. Children that already have SiteAPI or ReferencePointAPI, have RigidBodyAPI,
    or are joints are skipped. The function does not change any relationship;
    pass the returned lists to :func:`AddSitesToRobotLinks` to add the sites to the robot links
    relationship.

    Args:
        stage: The USD stage containing the robot.
        robot_prim: The USD prim representing the robot.
        sites_last: Ignored.

    Returns:
        Tuple of (all_sites, sites_by_parent_path). ``all_sites`` is a list of the
        site prims that this call detected and applied SiteAPI to, in order of appearance.
        ``sites_by_parent_path`` is a dict mapping parent link path strings to lists of
        those site prims. Both are empty if the stage or robot prim is invalid.

    """
    if not stage or not robot_prim or not robot_prim.IsValid():
        return [], {}

    from . import ApplySiteAPI

    all_sites: list[pxr.Usd.Prim] = []
    sites_by_parent: dict[str, list[pxr.Usd.Prim]] = {}

    for prim in pxr.Usd.PrimRange(robot_prim):
        if not prim.HasAPI(Classes.LINK_API.value):
            continue

        parent_path = str(prim.GetPath())
        link_sites = _detect_sites_for_link(prim)

        for site in link_sites:
            ApplySiteAPI(site)
            all_sites.append(site)
            sites_by_parent.setdefault(parent_path, []).append(site)

    return all_sites, sites_by_parent


def AddSitesToRobotLinks(
    robot_prim: pxr.Usd.Prim,
    sites: list[pxr.Usd.Prim] | None = None,
    sites_by_parent: dict[str, list[pxr.Usd.Prim]] | None = None,
    *,
    sites_last: bool = False,
) -> None:
    """Add sites to the robot's robotLinks relationship.

    Args:
        robot_prim: The USD prim representing the robot with RobotAPI.
        sites: List of all site prims (used when sites_last=True).
        sites_by_parent: Dict mapping parent link path to list of its sites
            (used when sites_last=False to insert sites after their parent).
        sites_last: If False (default), sites are inserted after their parent link.
            If True, all sites are appended at the end.

    """
    if not robot_prim or not robot_prim.IsValid():
        return
    if not robot_prim.HasAPI(Classes.ROBOT_API.value):
        return

    robot_links_rel = robot_prim.GetRelationship(Relations.ROBOT_LINKS.name)
    if not robot_links_rel:
        robot_links_rel = robot_prim.CreateRelationship(Relations.ROBOT_LINKS.name, custom=True)

    # Get current targets
    current_targets = list(robot_links_rel.GetTargets())

    if sites_last:
        # Append all sites at the end
        if sites:
            for site in sites:
                site_path = site.GetPath()
                if site_path not in current_targets and site.HasAPI(Classes.SITE_API.value):
                    current_targets.append(site_path)
    else:
        # Insert sites after their parent links
        if sites_by_parent:
            new_targets: list[pxr.Sdf.Path] = []
            for target in current_targets:
                new_targets.append(target)
                target_str = str(target)
                if target_str in sites_by_parent:
                    for site in sites_by_parent[target_str]:
                        if site.HasAPI(Classes.SITE_API.value):
                            new_targets.append(site.GetPath())
            current_targets = new_targets

    _set_targets_as_prepend(robot_links_rel, current_targets)


def ValidateRobotSchemaRelationships(
    robot_prim: pxr.Usd.Prim,
) -> tuple[list[pxr.Sdf.Path], list[pxr.Sdf.Path], list[pxr.Sdf.Path], list[pxr.Sdf.Path]]:
    """Validate existing robot schema relationships and identify invalid entries.

    Args:
        robot_prim: The robot prim with RobotAPI.

    Returns:
        Tuple of (valid_links, invalid_links, valid_joints, invalid_joints).

    """
    valid_links: list[pxr.Sdf.Path] = []
    invalid_links: list[pxr.Sdf.Path] = []
    valid_joints: list[pxr.Sdf.Path] = []
    invalid_joints: list[pxr.Sdf.Path] = []

    if not robot_prim or not robot_prim.IsValid():
        return valid_links, invalid_links, valid_joints, invalid_joints

    stage = robot_prim.GetStage()

    links_rel = robot_prim.GetRelationship(Relations.ROBOT_LINKS.name)
    if links_rel:
        for target in links_rel.GetTargets():
            prim = stage.GetPrimAtPath(target)
            if prim and prim.IsValid():
                valid_links.append(target)
            else:
                invalid_links.append(target)

    joints_rel = robot_prim.GetRelationship(Relations.ROBOT_JOINTS.name)
    if joints_rel:
        for target in joints_rel.GetTargets():
            prim = stage.GetPrimAtPath(target)
            if prim and prim.IsValid():
                valid_joints.append(target)
            else:
                invalid_joints.append(target)

    return valid_links, invalid_links, valid_joints, invalid_joints


def RebuildRelationshipAsPrepend(
    prim: pxr.Usd.Prim,
    rel_name: str,
    targets: list[pxr.Sdf.Path],
) -> None:
    """Rebuild a relationship using prepend list operations.

    Args:
        prim: The prim containing the relationship.
        rel_name: Name of the relationship.
        targets: List of target paths to set.

    """
    if not prim or not prim.IsValid():
        return

    rel = prim.GetRelationship(rel_name)
    if not rel:
        rel = prim.CreateRelationship(rel_name, custom=True)

    _set_targets_as_prepend(rel, targets)


def EnsurePrependListForRobotRelationships(robot_prim: pxr.Usd.Prim) -> None:
    """Ensure that robot links and joints relationships use prepend list.

    Args:
        robot_prim: The robot prim with RobotAPI.

    """
    if not robot_prim or not robot_prim.IsValid():
        return

    for rel_name in [Relations.ROBOT_LINKS.name, Relations.ROBOT_JOINTS.name]:
        rel = robot_prim.GetRelationship(rel_name)
        if not rel:
            continue

        targets = rel.GetTargets()
        if not targets:
            continue

        # Rebuild using prepend list to ensure proper layering behavior
        RebuildRelationshipAsPrepend(robot_prim, rel_name, list(targets))


def RecalculateRobotSchema(
    stage: pxr.Usd.Stage,
    robot_prim: pxr.Usd.Prim,
    articulation_prim: pxr.Usd.Prim | None = None,
    *,
    detect_sites: bool = False,
    sites_last: bool = False,
    force_update: bool = False,
    traversal: str = "dfs",
) -> tuple[pxr.Usd.Prim | None, pxr.Usd.Prim | None]:
    """Recalculate robot schema relationships while preserving existing order.

    By default this function preserves the order of existing valid items and
    appends newly discovered items at the end.  Invalid items are removed: an
    existing link stays valid while it is discovered, is a site or reference
    point, is a sub-robot, or carries LinkAPI outside a sub-robot.
    The first link in the existing ``robotLinks`` relationship is used as the
    traversal root, honoring the user's choice of base link.

    When ``force_update`` is True the existing relationship contents are
    ignored and the robot schema lists are rewritten from scratch using the
    articulation's auto-detected root, matching
    :func:`PopulateRobotSchemaFromArticulation`.

    Args:
        stage: Stage containing the robot articulation.
        robot_prim: Prim that already has the RobotAPI applied.
        articulation_prim: Prim that owns the PhysicsArticulationRootAPI.
        detect_sites: If True, detect and apply SiteAPI to child Xforms with no
            children under each link.
        sites_last: If False, new sites are added at the end after all existing
            items. If True, same behavior (sites at end).
        force_update: If True, discard the existing ``robotLinks`` and
            ``robotJoints`` targets and rewrite both relationships from scratch
            based on the current articulation. The current edit-target layer
            additionally authors ``deletedItems`` for any target contributed
            by other layers (references, adjacent sublayers, attachments)
            that is not present in the freshly-discovered list, so the local
            opinion fully defines the post-update state. If False (default),
            the existing order is preserved, invalid entries are removed, and
            only new prims are appended.
        traversal: Traversal strategy passed to the articulation walker.
            ``"dfs"`` (default) walks each branch to its tip before
            backtracking; ``"bfs"`` walks breadth-first.

    Returns:
        The detected root link prim and root joint prim.

    Raises:
        ValueError: If the stage or robot prim is invalid, or if ``traversal``
            is not ``"dfs"`` or ``"bfs"``.

    Example:

    .. code-block:: python

        >>> stage = omni.usd.get_context().get_stage()
        >>> robot = stage.GetPrimAtPath("/World/MyRobot")
        >>> root_link, root_joint = RecalculateRobotSchema(stage, robot, robot)

    """
    if not stage:
        raise ValueError("Stage is invalid.")
    if not robot_prim:
        raise ValueError("Robot prim is invalid.")

    if force_update:
        result = PopulateRobotSchemaFromArticulation(
            stage,
            robot_prim,
            articulation_prim,
            detect_sites=detect_sites,
            sites_last=sites_last,
            traversal=traversal,
        )
        # The freshly-authored prepend list reflects exactly what was discovered.
        # Suppress any opinion contributed by *other* layers (references,
        # adjacent sublayers, attachments) so the local layer's opinion is the
        # single source of truth for the post-force-update state. Without this,
        # an appended/prepended target authored on a different layer would
        # silently re-appear in composition.
        _author_cross_layer_deletes_for_robot_relationships(stage, robot_prim)
        return result

    # Read existing relationships to preserve order and extract user's base link
    existing_link_paths: list[pxr.Sdf.Path] = []
    existing_joint_paths: list[pxr.Sdf.Path] = []

    links_rel = robot_prim.GetRelationship(Relations.ROBOT_LINKS.name)
    if links_rel:
        existing_link_paths = list(links_rel.GetTargets())

    joints_rel = robot_prim.GetRelationship(Relations.ROBOT_JOINTS.name)
    if joints_rel:
        existing_joint_paths = list(joints_rel.GetTargets())

    # Use the first existing link as the traversal root (the user's chosen base link)
    root_link_override: pxr.Usd.Prim | None = None
    if existing_link_paths:
        first_link = stage.GetPrimAtPath(existing_link_paths[0])
        if first_link and first_link.IsValid():
            root_link_override = first_link

    root_link, root_joint, discovered_links, discovered_joints, sites_by_link, sub_robot_paths = (
        _discover_articulation_graph(
            stage,
            robot_prim,
            articulation_prim,
            detect_sites=detect_sites,
            root_link_override=root_link_override,
            traversal=traversal,
        )
    )

    # Fallback sweep (mirrors `PopulateRobotSchemaFromArticulation`). When the
    # articulation graph yields no joints — rigid-body-only drones/vehicles
    # without joints, or composition cases where the kinematic chain is not
    # linked through the articulation root — enumerate `robot_prim`'s
    # PrimRange directly and apply `JointAPI` / `LinkAPI`. Preserves the
    # `isaac:physics:robotLinks` / `robotJoints` relationships on
    # re-transform passes where the transformer rule branches into
    # `RecalculateRobotSchema` because the asset already carries
    # `IsaacRobotAPI` from a prior run.
    if not discovered_joints:
        visited_joints = {str(p.GetPath()) for p in discovered_joints}
        for prim in pxr.Usd.PrimRange(robot_prim):
            if prim.IsA(pxr.UsdPhysics.Joint):
                ApplyJointAPI(prim)
                # Defensive: guard against composition cases where `Apply`
                # silently no-ops (e.g. instance masters).
                if not prim.HasAPI(Classes.JOINT_API.value):
                    continue
                key = str(prim.GetPath())
                if key in visited_joints:
                    continue
                discovered_joints.append(prim)
                visited_joints.add(key)
    if not discovered_links or not discovered_joints:
        visited_links = {str(p.GetPath()) for p in discovered_links}
        for prim in pxr.Usd.PrimRange(robot_prim):
            if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                ApplyLinkAPI(prim)
                key = str(prim.GetPath())
                if key in visited_links:
                    continue
                discovered_links.append(prim)
                visited_links.add(key)

    # Flatten discovered sites
    all_discovered_sites: list[pxr.Usd.Prim] = []
    for sites in sites_by_link.values():
        all_discovered_sites.extend(sites)

    # Build sets for quick lookup
    discovered_link_paths = {str(p.GetPath()) for p in discovered_links}
    discovered_joint_paths = {str(p.GetPath()) for p in discovered_joints}
    discovered_site_paths = {str(p.GetPath()) for p in all_discovered_sites}

    # Existing sites stay valid, and so do existing links that carry LinkAPI, so frames without a rigid body
    # (for example converter-collapsed fixed joints) are kept. Links inside sub-robots belong to those robots.
    all_valid_link_paths = discovered_link_paths | discovered_site_paths | sub_robot_paths
    for prim in pxr.Usd.PrimRange(robot_prim):
        prim_path_str = str(prim.GetPath())
        if prim.HasAPI(Classes.SITE_API.value) or _has_reference_point_api(prim):
            all_valid_link_paths.add(prim_path_str)
        elif prim.HasAPI(Classes.LINK_API.value) and not any(
            prim_path_str.startswith(sp + "/") for sp in sub_robot_paths
        ):
            all_valid_link_paths.add(prim_path_str)

    # Build final link list: existing valid items first, then new links, then new sites
    final_links: list[pxr.Sdf.Path] = []
    seen_link_strs: set[str] = set()

    for path in existing_link_paths:
        path_str = str(path)
        if path_str in all_valid_link_paths:
            final_links.append(path)
            seen_link_strs.add(path_str)

    for link_prim in discovered_links:
        path_str = str(link_prim.GetPath())
        if path_str not in seen_link_strs:
            final_links.append(link_prim.GetPath())
            seen_link_strs.add(path_str)

    for site_prim in all_discovered_sites:
        path_str = str(site_prim.GetPath())
        if path_str not in seen_link_strs:
            final_links.append(site_prim.GetPath())
            seen_link_strs.add(path_str)

    # Build final joint list: prepend new root_joint, preserve existing, append new
    final_joints: list[pxr.Sdf.Path] = []
    seen_joint_strs: set[str] = set()
    existing_joint_path_strs = {str(p) for p in existing_joint_paths}

    root_joint_path_str = str(root_joint.GetPath()) if root_joint else None
    if root_joint and root_joint_path_str not in existing_joint_path_strs:
        final_joints.append(root_joint.GetPath())
        seen_joint_strs.add(root_joint_path_str)

    for path in existing_joint_paths:
        path_str = str(path)
        if path_str in discovered_joint_paths:
            final_joints.append(path)
            seen_joint_strs.add(path_str)

    for joint_prim in discovered_joints:
        path_str = str(joint_prim.GetPath())
        if path_str not in seen_joint_strs:
            final_joints.append(joint_prim.GetPath())
            seen_joint_strs.add(path_str)

    RebuildRelationshipAsPrepend(robot_prim, Relations.ROBOT_LINKS.name, final_links)
    RebuildRelationshipAsPrepend(robot_prim, Relations.ROBOT_JOINTS.name, final_joints)

    return root_link, root_joint
