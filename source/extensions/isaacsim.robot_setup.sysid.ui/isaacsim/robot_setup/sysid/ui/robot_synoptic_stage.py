# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read the geometry, joints, and masses a robot synoptic draws from an open USD stage.

Read-only: nothing here authors to the stage.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from .robot_synoptic import ProjectionAxes, SynopticBody, build_link_silhouettes

# A silhouette is a convex hull, so a few thousand points per link describe it fully.
_MAX_POINTS_PER_LINK = 4000


@dataclass(frozen=True)
class LinkGeometry:
    """World-space points of one rigid link's geometry."""

    points: np.ndarray


@dataclass(frozen=True)
class SynopticJoint:
    """One joint as the synoptic layout reads it."""

    path: str
    name: str
    kind: str
    parent_path: str
    child_path: str
    world_origin: tuple[float, float, float]
    created: bool = True

    def origin(self) -> tuple[float, float, float]:
        """Return the joint's world position.

        Returns:
            World-space joint origin.
        """
        return self.world_origin


@dataclass(frozen=True)
class SynopticLinkMass:
    """Authored mass of one rigid link."""

    path: str
    mass: float | None
    world_com: np.ndarray


@dataclass
class RobotSynopticData:
    """Everything the synoptic views draw for one robot."""

    joints: tuple[SynopticJoint, ...] = ()
    silhouettes: tuple[SynopticBody, ...] = ()
    axes: ProjectionAxes = ()
    masses: dict[str, SynopticLinkMass] = field(default_factory=dict)
    world_com: np.ndarray | None = None
    up_axis: int = 2


def stage_up_axis_index(stage: Usd.Stage) -> int:
    """Return the index of the stage's up axis.

    Args:
        stage: Stage to read.

    Returns:
        0, 1, or 2 for X, Y, or Z.
    """
    return {"X": 0, "Y": 1, "Z": 2}.get(str(UsdGeom.GetStageUpAxis(stage)), 2)


def _subsample(points: np.ndarray) -> np.ndarray:
    """Thin a link's points to about the per-link limit, keeping the extreme points along each axis."""
    if points.shape[0] <= _MAX_POINTS_PER_LINK:
        return points
    step = int(math.ceil(points.shape[0] / _MAX_POINTS_PER_LINK))
    extrema = points[np.concatenate((np.argmin(points, axis=0), np.argmax(points, axis=0)))]
    return np.vstack((points[::step], extrema))


def read_link_geometry(stage: Usd.Stage, link_path: str) -> LinkGeometry | None:
    """Collect the world-space points of the geometry that belongs to one rigid link.

    Geometry below a nested rigid body belongs to that body and is skipped. Meshes
    contribute their points; other shapes contribute the corners of their bounds.

    Args:
        stage: Stage containing the link.
        link_path: Rigid link prim path.

    Returns:
        The link's points, or ``None`` when it has no drawable geometry.
    """
    root = stage.GetPrimAtPath(link_path)
    if not root or not root.IsValid():
        return None
    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy]
    )
    collected: list[np.ndarray] = []
    iterator = iter(Usd.PrimRange(root, Usd.TraverseInstanceProxies()))
    for prim in iterator:
        if prim != root and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            iterator.PruneChildren()
            continue
        if not prim.IsA(UsdGeom.Gprim):
            continue
        local: np.ndarray | None = None
        if prim.IsA(UsdGeom.Mesh):
            values = UsdGeom.Mesh(prim).GetPointsAttr().Get()
            if values:
                local = np.asarray(values, dtype=np.float64).reshape(-1, 3)
        if local is None:
            # Shapes without points, such as cubes and capsules, contribute their oriented bounds.
            bound = bbox_cache.ComputeWorldBound(prim)
            extent = bound.GetRange()
            if extent.IsEmpty():
                continue
            low, high = extent.GetMin(), extent.GetMax()
            corners = np.array(
                [[x, y, z] for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])],
                dtype=np.float64,
            )
            collected.append(_transform(corners, np.asarray(bound.GetMatrix(), dtype=np.float64)))
            continue
        local_to_world = np.asarray(xform_cache.GetLocalToWorldTransform(prim), dtype=np.float64)
        collected.append(_transform(_subsample(local), local_to_world))
    if not collected:
        return None
    points = np.vstack(collected)
    if points.shape[0] < 3 or not np.isfinite(points).all():
        return None
    return LinkGeometry(_subsample(points))


def _transform(points: np.ndarray, matrix: np.ndarray) -> np.ndarray:
    """Apply a USD row-vector 4x4 transform to an array of points."""
    homogeneous = np.column_stack((points, np.ones(points.shape[0])))
    transformed = homogeneous @ matrix
    return transformed[:, :3] / transformed[:, 3, None]


def _first_target(relationship: Usd.Relationship | None) -> str:
    """Return the first target path of a relationship, or an empty string when there is none."""
    targets = relationship.GetTargets() if relationship else []
    return str(targets[0]) if targets else ""


def read_joint(stage: Usd.Stage, joint_path: str) -> SynopticJoint | None:
    """Read one joint's kind, the links it connects, and its world position.

    Args:
        stage: Stage containing the joint.
        joint_path: Joint prim path.

    Returns:
        The joint, or ``None`` when the prim is not a physics joint.
    """
    prim = stage.GetPrimAtPath(joint_path)
    joint = UsdPhysics.Joint(prim) if prim and prim.IsValid() else None
    if not joint:
        return None
    parent_path = _first_target(joint.GetBody0Rel())
    child_path = _first_target(joint.GetBody1Rel())
    origin = None
    for body_path, attribute in ((child_path, joint.GetLocalPos1Attr()), (parent_path, joint.GetLocalPos0Attr())):
        body = stage.GetPrimAtPath(body_path) if body_path else None
        if not body or not body.IsValid():
            continue
        local = attribute.Get() if attribute else None
        world = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        point = world.Transform(Gf.Vec3d(*(local if local is not None else (0.0, 0.0, 0.0))))
        origin = tuple(float(value) for value in point)
        break
    if origin is None:
        world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        origin = tuple(float(value) for value in world.ExtractTranslation())
    kind = "prismatic" if prim.IsA(UsdPhysics.PrismaticJoint) else "revolute"
    return SynopticJoint(joint_path, prim.GetName(), kind, parent_path, child_path, origin)


def read_link_mass(stage: Usd.Stage, link_path: str) -> SynopticLinkMass | None:
    """Read the authored mass and center of mass of one rigid link.

    Args:
        stage: Stage containing the link.
        link_path: Rigid link prim path.

    Returns:
        The link's mass record, or ``None`` when the prim is missing. The mass is ``None``
        when the stage authors no positive mass for the link.
    """
    prim = stage.GetPrimAtPath(link_path)
    if not prim or not prim.IsValid():
        return None
    api = UsdPhysics.MassAPI(prim)
    mass_attr = api.GetMassAttr() if api else None
    raw_mass = mass_attr.Get() if mass_attr and mass_attr.HasAuthoredValue() else None
    mass = float(raw_mass) * UsdPhysics.GetStageKilogramsPerUnit(stage) if raw_mass is not None else None
    if mass is not None and (not math.isfinite(mass) or mass <= 0.0):
        mass = None
    com_attr = api.GetCenterOfMassAttr() if api else None
    raw_com = com_attr.Get() if com_attr and com_attr.HasAuthoredValue() else None
    world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    point = world.Transform(Gf.Vec3d(*(raw_com if raw_com is not None else (0.0, 0.0, 0.0))))
    return SynopticLinkMass(link_path, mass, np.array([float(value) for value in point], dtype=np.float64))


def read_robot_synoptic(stage: Usd.Stage, link_paths: Sequence[str], joint_paths: Sequence[str]) -> RobotSynopticData:
    """Read what the joint and mass synoptics draw for a robot.

    Only rigid bodies are drawn as links, so a collider that carries its own mass
    does not appear as a second body on top of the link it belongs to.

    Args:
        stage: Stage containing the robot.
        link_paths: Link prim paths of the robot.
        joint_paths: Joint prim paths of the robot.

    Returns:
        Silhouettes in the default three-quarter view, joints, and per-link masses.
    """
    up_axis = stage_up_axis_index(stage)
    geometry: dict[str, LinkGeometry] = {}
    masses: dict[str, SynopticLinkMass] = {}
    for path in link_paths:
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid() or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        link_geometry = read_link_geometry(stage, path)
        if link_geometry is not None:
            geometry[path] = link_geometry
        mass = read_link_mass(stage, path)
        if mass is not None:
            masses[path] = mass
    axes, silhouettes = build_link_silhouettes(geometry, up_axis)
    joints = tuple(joint for joint in (read_joint(stage, path) for path in joint_paths) if joint is not None)
    weighted = np.zeros(3, dtype=np.float64)
    total = 0.0
    for mass in masses.values():
        if mass.mass is not None:
            total += mass.mass
            weighted += mass.mass * mass.world_com
    return RobotSynopticData(
        joints=joints,
        silhouettes=silhouettes,
        axes=axes,
        masses=masses,
        world_com=weighted / total if total > 0.0 else None,
        up_axis=up_axis,
    )


def owning_body_path(stage: Usd.Stage, path: str) -> str:
    """Return the rigid body a prim belongs to: itself, or its nearest rigid-body ancestor.

    Args:
        stage: Stage containing the prim.
        path: Prim path.

    Returns:
        Rigid body path, or the given path when no rigid body owns it.
    """
    prim = stage.GetPrimAtPath(path)
    while prim and prim.IsValid() and not prim.IsPseudoRoot():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
        prim = prim.GetParent()
    return path
