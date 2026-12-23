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

"""Utilities for converting MJCF actuator and joint data to shared physics schemas."""

from __future__ import annotations

import math
import os
from collections import defaultdict

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from pxr import Gf, Sdf, Usd, UsdPhysics
from usd.schema.isaac.robot_schema.utils import GetJointLocalTransform

from .physx_types import PhysxSchema

_logger = Logger(__name__)

_NEWTON_JOINT_API = "NewtonJointAPI"
_NEWTON_JOINT_ATTRIBUTE_NAMES = (
    "newton:armature",
    "newton:damping",
    "newton:friction",
    "newton:velocityLimit",
    "newton:limitStiffness",
    "newton:limitDamping",
)
_NEWTON_TO_PHYSX_JOINT_AXIS_ATTRIBUTES = (
    ("newton:armature", "armature"),
    ("newton:damping", "viscousFrictionCoefficient"),
    ("newton:velocityLimit", "maxJointVelocity"),
)


_REVOLUTE_AXIS_TO_D6_TOKEN = {
    "X": UsdPhysics.Tokens.rotX,
    "Y": UsdPhysics.Tokens.rotY,
    "Z": UsdPhysics.Tokens.rotZ,
}

_PRISMATIC_AXIS_TO_D6_TOKEN = {
    "X": UsdPhysics.Tokens.transX,
    "Y": UsdPhysics.Tokens.transY,
    "Z": UsdPhysics.Tokens.transZ,
}
_PHYSX_D6_JOINT_AXIS_TOKENS = frozenset((UsdPhysics.Tokens.rotX, UsdPhysics.Tokens.rotY, UsdPhysics.Tokens.rotZ))


@ovpc.profile(
    name="mjc_to_physx_conversion_utils.convert_mjc_to_physx",
    category="isaacsim.asset.importer.utils",
    modes=ovpc.InstrumentationMode.NVTX,
)
def convert_mjc_to_physx(stage: Usd.Stage) -> None:
    """Convert MJCF actuators to standard drives and prepare PhysX D6 overlays.

    Combine a stateless, undamped position servo and a velocity servo targeting
    the same joint when neither actuator has individual force or control limits.
    Single actuators also require stateless dynamics and unrestricted controls.
    Unsupported combinations warn and leave drive gains and force limits unchanged.
    Preserve existing force limits when MJCF defines no enabled force limit.

    Args:
        stage: USD stage to update with shared physics schemas.

    Raises:
        ValueError: If an actuator has no target or its target joint is invalid.
    """
    actuators_by_joint: dict[Sdf.Path, list[Usd.Prim]] = defaultdict(list)
    for prim in stage.Traverse():
        if prim.GetTypeName() == "MjcActuator":
            targets = prim.GetRelationship("mjc:target").GetTargets()
            if not targets:
                raise ValueError(f"MJCF actuator {prim.GetPath()} has no target")
            actuators_by_joint[targets[0]].append(prim)
        elif prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            convert_mjc_joint_to_physx(prim, stage)
    for actuators in actuators_by_joint.values():
        _convert_mjc_actuators_to_physics(actuators, stage)


def _read_mjc_force_limit(prim: Usd.Prim, range_name: str, limited_name: str) -> float | None:
    """Read a symmetric force magnitude, honoring disabled and unspecified MJCF limits."""
    limited_attr = prim.GetAttribute(limited_name)
    limited = limited_attr.Get() if limited_attr else None
    if limited == "false":
        return None
    max_attr = prim.GetAttribute(f"{range_name}:max")
    upper = max_attr.Get() if max_attr else None
    if upper is None:
        return None
    min_attr = prim.GetAttribute(f"{range_name}:min")
    lower = min_attr.Get() if min_attr else None
    if lower is None:
        lower = -upper
    # Schema defaults are [0, 0], which mean unlimited in auto mode.
    if limited != "true" and lower >= upper:
        return None
    if lower != -upper:
        _logger.warning(
            f"Asymmetric force range {range_name} on {prim.GetPath()} cannot be represented by a physics drive; "
            "using the larger absolute bound"
        )
    return max(abs(lower), abs(upper))


@ovpc.profile(
    name="mjc_to_physx_conversion_utils.convert_mjc_actuator_to_physics",
    category="isaacsim.asset.importer.utils",
    modes=ovpc.InstrumentationMode.NVTX,
)
def convert_mjc_actuator_to_physics(mjc_actuator: Usd.Prim, stage: Usd.Stage) -> None:
    """Convert a single MJCF actuator to a PhysX drive.

    Use ``convert_mjc_to_physx`` to combine actuators sharing a target joint.
    Unsupported control limits or dynamics warn and leave the drive unchanged.
    Preserve existing force limits when MJCF defines no enabled force limit.

    Args:
        mjc_actuator: MJCF actuator prim.
        stage: USD stage containing the target joint prim.

    Raises:
        ValueError: If the actuator is invalid, has no target, or targets an invalid joint.
    """
    if not mjc_actuator.IsValid():
        raise ValueError(f"MJCF actuator prim not found at path: {mjc_actuator.GetPath()}")
    _convert_mjc_actuators_to_physics([mjc_actuator], stage)


def _convert_mjc_actuators_to_physics(actuators: list[Usd.Prim], stage: Usd.Stage) -> None:
    """Author one drive from source actuator parameters without accumulating existing drive values.

    Args:
        actuators: Nonempty list of actuators sharing a target joint.
        stage: USD stage containing the target joint.

    Raises:
        ValueError: If the first actuator has no target or targets an invalid joint.
    """
    targets = actuators[0].GetRelationship("mjc:target").GetTargets()
    if not targets:
        raise ValueError(f"MJCF actuator {actuators[0].GetPath()} has no target")
    joint = stage.GetPrimAtPath(targets[0])
    if not joint.IsValid():
        raise ValueError(f"Joint prim not found at path: {targets[0]}")
    if joint.IsA(UsdPhysics.RevoluteJoint):
        drive_instance = "angular"
    elif joint.IsA(UsdPhysics.PrismaticJoint):
        drive_instance = "linear"
    else:
        return

    for actuator in actuators:
        reason = _read_actuator_drive_error(actuator)
        if reason:
            _logger.warning(
                f"Cannot convert MJCF actuator {actuator.GetPath()} on {joint.GetPath()} into a USD drive: "
                f"{reason}; leaving drive gains and force limits unchanged"
            )
            return

    gains = [_read_mjc_actuator_gains(actuator, joint, drive_instance) for actuator in actuators]
    limits = [_read_mjc_force_limit(actuator, "mjc:forceRange", "mjc:forceLimited") for actuator in actuators]
    if len(actuators) > 1:
        reason = _read_actuator_combination_error(actuators, gains, limits)
        if reason:
            paths = ", ".join(str(actuator.GetPath()) for actuator in actuators)
            _logger.warning(
                f"Cannot combine MJCF actuators [{paths}] on {joint.GetPath()} into one USD drive: "
                f"{reason}; leaving drive gains and force limits unchanged"
            )
            return

    drive = UsdPhysics.DriveAPI.Apply(joint, drive_instance)
    force_limits = []
    if len(actuators) == 1 and limits[0] is not None:
        gear_attr = actuators[0].GetAttribute("mjc:gear")
        gear = gear_attr.Get() if gear_attr else None
        force_limits.append(abs(gear[0] if gear else 1.0) * limits[0])
    joint_limit = _read_mjc_force_limit(joint, "mjc:actuatorfrcrange", "mjc:actuatorfrclimited")
    if joint_limit is not None:
        force_limits.append(joint_limit)
    if force_limits:
        drive.CreateMaxForceAttr().Set(min(force_limits))
    supported_gains = [gain for gain in gains if gain is not None]
    if len(supported_gains) == len(actuators):
        drive.CreateStiffnessAttr().Set(math.fsum(gain[0] for gain in supported_gains))
        drive.CreateDampingAttr().Set(math.fsum(gain[1] for gain in supported_gains))


def _read_actuator_combination_error(
    actuators: list[Usd.Prim], gains: list[tuple[float, float] | None], limits: list[float | None]
) -> str | None:
    """Return why a shared-joint actuator group cannot map to independent drive targets."""
    supported_gains = [gain for gain in gains if gain is not None]
    if len(actuators) != 2 or len(supported_gains) != 2:
        return "requires one supported position servo and one supported velocity servo"
    positions = [gain for gain in supported_gains if gain[0] > 0]
    velocities = [gain for gain in supported_gains if gain[0] == 0 and gain[1] > 0]
    if len(positions) != 1 or len(velocities) != 1 or positions[0][1] != 0:
        return "requires an undamped position servo and a velocity servo with independent targets"
    if any(limit is not None for limit in limits):
        return "individual actuator force limits cannot be represented by one drive force limit"
    return None


def _read_actuator_drive_error(actuator: Usd.Prim) -> str | None:
    """Return why an actuator's controls or dynamics cannot map to a drive."""
    dyn_attr = actuator.GetAttribute("mjc:dynType")
    if dyn_attr and dyn_attr.Get() not in (None, "none"):
        return "actuator dynamics cannot be represented by a drive"
    limited_attr = actuator.GetAttribute("mjc:ctrlLimited")
    limited = limited_attr.Get() if limited_attr else None
    lower_attr = actuator.GetAttribute("mjc:ctrlRange:min")
    upper_attr = actuator.GetAttribute("mjc:ctrlRange:max")
    lower = lower_attr.Get() if lower_attr else 0.0
    upper = upper_attr.Get() if upper_attr else 0.0
    if limited == "true" or (limited != "false" and lower is not None and upper is not None and lower < upper):
        return "actuator control limits cannot be represented by a drive"
    return None


def _read_mjc_actuator_gains(
    mjc_actuator: Usd.Prim, joint: Usd.Prim, drive_instance: str
) -> tuple[float, float] | None:
    """Read supported actuator gains in USD drive units, including transmission scaling."""
    gear_attr = mjc_actuator.GetAttribute("mjc:gear")
    gear = gear_attr.Get() if gear_attr else None
    gain_scale = (gear[0] if gear else 1.0) ** 2
    if drive_instance == "angular":
        gain_scale *= math.pi / 180.0

    # Retrieve gainPrm and biasPrm arrays from MJCF actuator
    gain_prm = (
        mjc_actuator.GetAttribute("mjc:gainPrm").Get() if mjc_actuator.GetAttribute("mjc:gainPrm").IsValid() else None
    )
    bias_prm = (
        mjc_actuator.GetAttribute("mjc:biasPrm").Get() if mjc_actuator.GetAttribute("mjc:biasPrm").IsValid() else None
    )

    # Retrieve gainType and biasType from MJCF actuator
    gain_type = (
        mjc_actuator.GetAttribute("mjc:gainType").Get() if mjc_actuator.GetAttribute("mjc:gainType").IsValid() else None
    )
    bias_type = (
        mjc_actuator.GetAttribute("mjc:biasType").Get() if mjc_actuator.GetAttribute("mjc:biasType").IsValid() else None
    )

    if not bias_prm or len(bias_prm) < 3 or not gain_prm or len(gain_prm) < 3:
        _logger.warning(
            "Gain and bias prm arrays are not available or supported for actuator "
            f"{mjc_actuator.GetPath()} for joint {joint.GetPath()}, physics drive stiffness and damping will not be "
            "created"
        )
        return None

    if not gain_type or gain_type != "fixed" or not bias_type or bias_type != "affine":
        _logger.warning(
            "Gain type or bias type not available or supported for actuator "
            f"{mjc_actuator.GetPath()} for joint {joint.GetPath()}, physics drive stiffness and damping will not be "
            "created"
        )
        return None

    # position control
    # "gainprm" = [kp, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    # "biasprm" = [0, -kp, -kd, 0, 0, 0, 0, 0, 0, 0]
    # stiffness = kp
    # damping = kd

    if (
        gain_prm[0] > 0
        and gain_prm[1] == 0
        and gain_prm[2] == 0
        and bias_prm[0] == 0
        and bias_prm[1] < 0
        and bias_prm[2] <= 0
        and gain_prm[0] == -bias_prm[1]
    ):
        actuator_stiffness = gain_prm[0] * gain_scale
        actuator_damping = -bias_prm[2] * gain_scale

        return actuator_stiffness, actuator_damping

    # velocity control
    # "gainprm" = [kd, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    # "biasprm" = [0, 0, -kd, 0, 0, 0, 0, 0, 0, 0]
    # stiffness = 0
    # damping = kd

    elif (
        gain_prm[0] > 0
        and gain_prm[1] == 0
        and gain_prm[2] == 0
        and bias_prm[0] == 0
        and bias_prm[1] == 0
        and bias_prm[2] < 0
        and gain_prm[0] == -bias_prm[2]
    ):
        actuator_damping = -bias_prm[2] * gain_scale

        return 0.0, actuator_damping
    else:
        _logger.warning(
            "Gain and bias prm arrays are not in the expected format for actuator "
            f"{mjc_actuator.GetPath()} for joint {joint.GetPath()}, physics drive stiffness and damping will not be "
            "created"
        )
    return None


def convert_mjc_joint_to_physx(joint: Usd.Prim, stage: Usd.Stage) -> None:
    """Convert the MJCF joint reference position to a drive target.

    Args:
        joint: MJCF joint prim.
        stage: USD stage containing the joint prim.
    """
    joint_target_position = joint.GetAttribute("mjc:ref").Get() if joint.GetAttribute("mjc:ref").IsValid() else None
    if joint_target_position:
        if joint.IsA(UsdPhysics.RevoluteJoint):
            joint_type = "angular"
        elif joint.IsA(UsdPhysics.PrismaticJoint):
            joint_type = "linear"
        else:
            return

        if joint.HasAPI(UsdPhysics.DriveAPI, joint_type):
            drive_api = UsdPhysics.DriveAPI(joint, joint_type)
        else:
            drive_api = UsdPhysics.DriveAPI.Apply(joint, joint_type)

        drive_api.CreateTargetPositionAttr().Set(joint_target_position)


def _joint_axis_d6_token(joint_prim: Usd.Prim) -> str | None:
    """Return the D6 axis token for a single-axis revolute or prismatic joint.

    Args:
        joint_prim: The USD joint prim.

    Returns:
        D6 axis token (e.g. ``"rotX"``, ``"transY"``) or ``None`` if the
        joint has no recognizable ``physics:axis`` value or is not a
        single-axis joint type.
    """
    axis_attr = joint_prim.GetAttribute("physics:axis")
    if not axis_attr or not axis_attr.IsValid():
        return None
    axis_value = axis_attr.Get()
    if not axis_value:
        return None
    axis_value = str(axis_value).upper()
    if joint_prim.IsA(UsdPhysics.RevoluteJoint):
        return _REVOLUTE_AXIS_TO_D6_TOKEN.get(axis_value)
    if joint_prim.IsA(UsdPhysics.PrismaticJoint):
        return _PRISMATIC_AXIS_TO_D6_TOKEN.get(axis_value)
    return None


def _joint_axis_in_frame(joint: Usd.Prim, reference: Usd.Prim) -> tuple[Gf.Vec3d, Gf.Vec3d, Gf.Vec3f, Gf.Vec3f] | None:
    """Resolve a source axis in the reference joint frame and return both pivots.

    Args:
        joint: Single-axis source joint.
        reference: Joint whose local frames will be used by the D6 host.

    Returns:
        The axis direction in each reference body frame and the local pivots on
        body0 and body1, or None when the transforms cannot be read.
    """
    token = _joint_axis_d6_token(joint)
    if token is None:
        return None
    axis_index = "XYZ".index(token[-1])
    axis = Gf.Vec3d(0)
    axis[axis_index] = 1
    directions: list[Gf.Vec3d] = []
    local_transforms: list[Gf.Matrix4f] = []
    for body_index in (0, 1):
        source_transform = GetJointLocalTransform(UsdPhysics.Joint(joint), body_index)
        reference_transform = GetJointLocalTransform(UsdPhysics.Joint(reference), body_index)
        if source_transform is None or reference_transform is None:
            return None
        source_rotation = source_transform.ExtractRotation()
        reference_rotation = reference_transform.ExtractRotation()
        direction = reference_rotation.GetInverse().TransformDir(source_rotation.TransformDir(axis))
        directions.append(direction.GetNormalized())
        local_transforms.append(source_transform)
    return (
        directions[0],
        directions[1],
        local_transforms[0].ExtractTranslation(),
        local_transforms[1].ExtractTranslation(),
    )


def _joint_group_basis(
    directions: list[Gf.Vec3d],
) -> tuple[Gf.Rotation, list[tuple[int, float] | None], list[int]]:
    """Build a right-handed D6 basis from mutually orthogonal joint axes.

    Returns a rotation from D6 coordinates to the reference joint frame, one
    ``(basis_index, sign)`` pair per input direction, and indices of directions
    that cannot be represented by the same orthogonal basis.
    """
    identity_rotation = Gf.Rotation(Gf.Vec3d(1, 0, 0), 0.0)
    accepted: list[tuple[int, Gf.Vec3d]] = []
    dropped: list[int] = []
    basis_indices: list[int | None] = [None] * len(directions)
    for direction_index, direction in enumerate(directions):
        basis_index = None
        incompatible = False
        for accepted_index, (_, axis) in enumerate(accepted):
            alignment = Gf.Dot(direction, axis)
            if abs(alignment) >= 1.0 - 1e-5:
                basis_index = accepted_index
                break
            if abs(alignment) > 1e-5:
                incompatible = True
                break
        if basis_index is not None:
            basis_indices[direction_index] = basis_index
            continue
        if incompatible or len(accepted) == 3:
            dropped.append(direction_index)
            continue
        accepted.append((direction_index, direction.GetNormalized()))
        basis_indices[direction_index] = len(accepted) - 1

    if not accepted:
        return identity_rotation, [], dropped

    basis = [axis for _, axis in accepted]
    while len(basis) < 3:
        if len(basis) == 1:
            canonical = min(
                (Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1)),
                key=lambda candidate: abs(Gf.Dot(candidate, basis[0])),
            )
            perpendicular = canonical - basis[0] * Gf.Dot(canonical, basis[0])
            basis.append(perpendicular.GetNormalized())
        else:
            basis.append(Gf.Cross(basis[0], basis[1]).GetNormalized())
    if len(accepted) == 3:
        basis[2] = Gf.Cross(basis[0], basis[1]).GetNormalized()

    assignments: list[tuple[int, float] | None] = [None] * len(directions)
    for direction_index, basis_index in enumerate(basis_indices):
        if basis_index is None:
            continue
        sign = 1.0 if Gf.Dot(directions[direction_index], basis[basis_index]) >= 0 else -1.0
        assignments[direction_index] = (basis_index, sign)
    rotation = Gf.Matrix3d(
        *basis[0],
        *basis[1],
        *basis[2],
    ).ExtractRotation()

    # Preserve the canonical D6 axes when the group already uses them.
    canonical_assignments: list[tuple[int, float] | None] = [None] * len(directions)
    canonical_basis = True
    for direction_index, direction in enumerate(directions):
        if direction_index in dropped:
            continue
        axis_index = max(range(3), key=lambda index: abs(direction[index]))
        if not Gf.IsClose(abs(direction[axis_index]), 1.0, 1e-5):
            canonical_basis = False
            break
        canonical_assignments[direction_index] = (
            axis_index,
            1.0 if direction[axis_index] > 0 else -1.0,
        )
    if canonical_basis:
        return identity_rotation, canonical_assignments, dropped

    return rotation, assignments, dropped


def _group_joints_by_body_pair(stage: Usd.Stage) -> dict[tuple, list[Usd.Prim]]:
    """Group revolute/prismatic joints by their ``(body0, body1)`` targets.

    Uses ``TraverseAll`` so joints contributed by a sublayered physics
    layer (under ``over`` ancestors) are still found when the stage is
    rooted at a PhysX overlay layer.

    Args:
        stage: USD stage to traverse.

    Returns:
        Mapping from ``(body0_paths, body1_paths)`` to the joint prims
        sharing that body pair.
    """
    groups: dict[tuple, list[Usd.Prim]] = defaultdict(list)
    for prim in stage.TraverseAll():
        if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)):
            continue
        # Skip prims a previous pass already deactivated so re-runs are idempotent.
        if not prim.IsActive():
            continue
        joint = UsdPhysics.Joint(prim)
        body0_rel = joint.GetBody0Rel()
        body1_rel = joint.GetBody1Rel()
        body0 = tuple(str(t) for t in (body0_rel.GetTargets() if body0_rel else []))
        body1 = tuple(str(t) for t in (body1_rel.GetTargets() if body1_rel else []))
        groups[(body0, body1)].append(prim)
    return groups


def _snapshot_ancestor_specifiers(layer: Sdf.Layer, path: Sdf.Path) -> list[tuple[Sdf.Path, Sdf.Specifier, str]]:
    """Snapshot ``(path, specifier, typeName)`` for each existing ancestor spec of *path*.

    Args:
        layer: Layer containing the ancestor prim specs.
        path: Prim path whose ancestors should be inspected.

    Returns:
        Existing ancestor prim paths with their original specifier and type name.
    """
    snapshot: list[tuple[Sdf.Path, Sdf.Specifier, str]] = []
    parent = path.GetParentPath()
    while parent != Sdf.Path.absoluteRootPath and not parent.isEmpty:
        spec = layer.GetPrimAtPath(parent)
        if spec is not None:
            snapshot.append((parent, spec.specifier, spec.typeName))
        parent = parent.GetParentPath()
    return snapshot


def _restore_ancestor_specifiers(layer: Sdf.Layer, snapshot: list[tuple[Sdf.Path, Sdf.Specifier, str]]) -> None:
    """Restore ancestor specifier/typeName values previously saved by ``_snapshot_ancestor_specifiers``.

    Prevents ``def Joint`` authoring from silently promoting ``over``
    ancestors to ``def``.

    Args:
        layer: Layer containing the ancestor prim specs to restore.
        snapshot: Ancestor specifier/typeName records produced by ``_snapshot_ancestor_specifiers``.
    """
    for path, specifier, type_name in snapshot:
        spec = layer.GetPrimAtPath(path)
        if spec is None:
            continue
        if spec.specifier != specifier:
            spec.specifier = specifier
        if spec.typeName != type_name:
            spec.typeName = type_name


def _convert_overconstrained_group_to_d6(
    stage: Usd.Stage,
    joints: list[Usd.Prim],
    body0: tuple,
    body1: tuple,
    source_joint_remap: dict[Sdf.Path, Sdf.Path],
) -> bool:
    """Combine one over-constrained joint group into a D6 joint.

    The first joint becomes the D6 host (its path is reused so external
    references stay valid); every other joint in the group is either
    folded in as another D6 axis or deactivated.

    Args:
        stage: USD stage being edited.
        joints: Joint prims sharing the same body pair (length >= 2).
        body0: Tuple of body0 target paths (used for logging only).
        body1: Tuple of body1 target paths (used for logging only).
        source_joint_remap: Output map populated with
            ``source_joint_path -> d6_joint_path`` for each joint folded
            into the D6 — used by the Newton mimic rewriter.

    Returns:
        ``True`` if a D6 was constructed, ``False`` if no joint in the
        group had a recognizable axis.
    """
    # Defer picking the primary until axis assignment is done so the host
    # never lands on a path that's about to be deactivated.
    group_paths = [j.GetPath() for j in joints]
    axis_assignments: list[tuple[Usd.Prim, str, float]] = []
    dropped_joints: list[Usd.Prim] = []
    used_axes: set[str] = set()
    reference = next((joint for joint in joints if _joint_axis_d6_token(joint) is not None), None)
    if reference is None:
        return False
    reference_frame0 = GetJointLocalTransform(UsdPhysics.Joint(reference), 0)
    reference_frame1 = GetJointLocalTransform(UsdPhysics.Joint(reference), 1)
    if reference_frame0 is None or reference_frame1 is None:
        _logger.warning(f"Joint group {group_paths} cannot share a D6 frame because its reference frame is incomplete")
        return False

    frame_data: list[tuple[Usd.Prim, Gf.Vec3d, Gf.Vec3f, Gf.Vec3f]] = []
    for joint in joints:
        if _joint_axis_d6_token(joint) is None:
            _logger.warning(
                f"Joint {joint.GetPath()} has no recognizable single axis and cannot be encoded as a D6 axis; "
                "its DOF will be lost in the PhysX variant"
            )
            dropped_joints.append(joint)
            continue
        resolved = _joint_axis_in_frame(joint, reference)
        if resolved is None:
            _logger.warning(
                f"Joint {joint.GetPath()} has an axis that does not agree in the two reference frames and "
                "cannot be encoded as a D6 axis; its DOF will be lost in the PhysX variant"
            )
            dropped_joints.append(joint)
            continue
        body0_direction, body1_direction, local_pos0, local_pos1 = resolved
        if not Gf.IsClose(local_pos0, reference_frame0.ExtractTranslation(), 1e-5) or not Gf.IsClose(
            local_pos1, reference_frame1.ExtractTranslation(), 1e-5
        ):
            _logger.warning(
                f"Joint group {group_paths} cannot share a D6 frame: joint {joint.GetPath()} has a different "
                "pivot on body0 or body1; no joints in the group were converted"
            )
            return False
        if not Gf.IsClose(body0_direction, body1_direction, 1e-5):
            _logger.warning(
                f"Joint {joint.GetPath()} has an axis that does not agree in the two reference frames and "
                "cannot be encoded as a D6 axis; its DOF will be lost in the PhysX variant"
            )
            dropped_joints.append(joint)
            continue
        direction = body0_direction
        frame_data.append((joint, direction, local_pos0, local_pos1))

    basis_rotation, direction_assignments, direction_dropped = _joint_group_basis(
        [direction for _, direction, _, _ in frame_data]
    )
    for index in direction_dropped:
        joint = frame_data[index][0]
        _logger.warning(
            f"Joint {joint.GetPath()} has an axis that is not orthogonal to the common D6 basis and cannot be "
            "encoded; its DOF will be lost in the PhysX variant"
        )
        dropped_joints.append(joint)

    for index, assignment in enumerate(direction_assignments):
        if assignment is None:
            continue
        joint = frame_data[index][0]
        axis_index, sign = assignment
        token_map = _REVOLUTE_AXIS_TO_D6_TOKEN if joint.IsA(UsdPhysics.RevoluteJoint) else _PRISMATIC_AXIS_TO_D6_TOKEN
        token = token_map["XYZ"[axis_index]]
        if token in used_axes:
            _logger.warning(
                f"Joint {joint.GetPath()} duplicates D6 axis '{token}' in over-constrained "
                f"group {group_paths}; its DOF will be lost in the "
                "PhysX variant"
            )
            dropped_joints.append(joint)
            continue
        used_axes.add(token)
        axis_assignments.append((joint, token, sign))

    if not axis_assignments:
        return False

    # Host the D6 on the first joint that actually contributed an axis.
    primary, _, _ = axis_assignments[0]
    primary_path = primary.GetPath()
    _logger.warning(
        f"Over-constrained joint group with {len(joints)} joints ({group_paths}) "
        f"between bodies {body0} and {body1} is being collapsed into single D6 joint at {primary_path}. "
        "Only one DOF per axis will be preserved; duplicate or unrecognized axes will be dropped."
    )

    primary_joint_api = UsdPhysics.Joint(primary)
    local_pos0 = reference_frame0.ExtractTranslation()
    local_pos1 = reference_frame1.ExtractTranslation()
    if basis_rotation.GetAngle() <= 1e-8:
        local_rot0 = primary_joint_api.GetLocalRot0Attr().Get()
        local_rot1 = primary_joint_api.GetLocalRot1Attr().Get()
    else:
        local_rot0_quat = (
            (Gf.Matrix3d(basis_rotation) * Gf.Matrix3d(reference_frame0.ExtractRotation())).ExtractRotation().GetQuat()
        )
        local_rot1_quat = (
            (Gf.Matrix3d(basis_rotation) * Gf.Matrix3d(reference_frame1.ExtractRotation())).ExtractRotation().GetQuat()
        )
        local_rot0 = Gf.Quatf(local_rot0_quat.GetReal(), Gf.Vec3f(local_rot0_quat.GetImaginary()))
        local_rot1 = Gf.Quatf(local_rot1_quat.GetReal(), Gf.Vec3f(local_rot1_quat.GetImaginary()))
    primary_break_force = primary_joint_api.GetBreakForceAttr() if primary_joint_api.GetBreakForceAttr() else None
    primary_break_torque = primary_joint_api.GetBreakTorqueAttr() if primary_joint_api.GetBreakTorqueAttr() else None
    primary_collisions = (
        primary_joint_api.GetCollisionEnabledAttr() if primary_joint_api.GetCollisionEnabledAttr() else None
    )
    primary_excl = (
        primary_joint_api.GetExcludeFromArticulationAttr()
        if primary_joint_api.GetExcludeFromArticulationAttr()
        else None
    )

    # Snapshot per-axis limits/drive params before retyping the primary.
    axis_state: list[tuple[str, dict, dict, dict]] = []
    for joint, token, sign in axis_assignments:
        limit_state: dict = {}
        lower_attr = joint.GetAttribute("physics:lowerLimit")
        upper_attr = joint.GetAttribute("physics:upperLimit")
        if lower_attr and lower_attr.IsValid() and lower_attr.HasAuthoredValue():
            limit_state["low"] = lower_attr.Get()
        if upper_attr and upper_attr.IsValid() and upper_attr.HasAuthoredValue():
            limit_state["high"] = upper_attr.Get()
        if sign < 0 and limit_state:
            limit_state = {"low": -upper_attr.Get(), "high": -lower_attr.Get()}

        drive_state: dict = {}
        drive_instance = "angular" if joint.IsA(UsdPhysics.RevoluteJoint) else "linear"
        if joint.HasAPI(UsdPhysics.DriveAPI, drive_instance):
            src_drive = UsdPhysics.DriveAPI(joint, drive_instance)
            for key, getter_name in (
                ("damping", "GetDampingAttr"),
                ("stiffness", "GetStiffnessAttr"),
                ("max_force", "GetMaxForceAttr"),
                ("target_position", "GetTargetPositionAttr"),
                ("target_velocity", "GetTargetVelocityAttr"),
                ("type", "GetTypeAttr"),
            ):
                src_attr = getattr(src_drive, getter_name)()
                if src_attr and src_attr.IsValid() and src_attr.HasAuthoredValue():
                    drive_state[key] = src_attr.Get()
            for key in ("target_position", "target_velocity"):
                if key in drive_state:
                    drive_state[key] *= sign

        joint_axis_state: dict = {}
        for newton_attr_name, physx_attr_name in _NEWTON_TO_PHYSX_JOINT_AXIS_ATTRIBUTES:
            src_attr = joint.GetAttribute(newton_attr_name)
            if src_attr and src_attr.IsValid() and src_attr.HasAuthoredValue():
                joint_axis_state[physx_attr_name] = src_attr.Get()
        friction_attr = joint.GetAttribute("newton:friction")
        if friction_attr and friction_attr.IsValid() and friction_attr.HasAuthoredValue():
            friction = friction_attr.Get()
            joint_axis_state["staticFrictionEffort"] = friction
            joint_axis_state["dynamicFrictionEffort"] = friction

        axis_state.append((token, limit_state, drive_state, joint_axis_state))

    edit_layer = stage.GetEditTarget().GetLayer()
    ancestor_snapshot = _snapshot_ancestor_specifiers(edit_layer, primary_path)

    d6_joint = UsdPhysics.Joint.Define(stage, primary_path)
    if list(body0):
        d6_joint.CreateBody0Rel().SetTargets([Sdf.Path(p) for p in body0])
    if list(body1):
        d6_joint.CreateBody1Rel().SetTargets([Sdf.Path(p) for p in body1])
    if local_pos0 is not None:
        d6_joint.CreateLocalPos0Attr().Set(local_pos0)
    if local_pos1 is not None:
        d6_joint.CreateLocalPos1Attr().Set(local_pos1)
    if local_rot0 is not None:
        d6_joint.CreateLocalRot0Attr().Set(local_rot0)
    if local_rot1 is not None:
        d6_joint.CreateLocalRot1Attr().Set(local_rot1)
    if primary_break_force and primary_break_force.HasAuthoredValue():
        d6_joint.CreateBreakForceAttr().Set(primary_break_force.Get())
    if primary_break_torque and primary_break_torque.HasAuthoredValue():
        d6_joint.CreateBreakTorqueAttr().Set(primary_break_torque.Get())
    if primary_collisions and primary_collisions.HasAuthoredValue():
        d6_joint.CreateCollisionEnabledAttr().Set(primary_collisions.Get())
    if primary_excl and primary_excl.HasAuthoredValue():
        d6_joint.CreateExcludeFromArticulationAttr().Set(primary_excl.Get())
    d6_joint.CreateJointEnabledAttr().Set(True)

    d6_prim = d6_joint.GetPrim()

    # A generic USD joint leaves every axis free unless explicitly constrained.
    for token in (*_REVOLUTE_AXIS_TO_D6_TOKEN.values(), *_PRISMATIC_AXIS_TO_D6_TOKEN.values()):
        if token not in used_axes:
            limit = UsdPhysics.LimitAPI.Apply(d6_prim, token)
            limit.CreateLowAttr().Set(1.0)
            limit.CreateHighAttr().Set(-1.0)

    for joint, token, _ in axis_assignments:
        d6_prim.CreateRelationship(f"isaacsim:sourceJoint:{token}", custom=True).SetTargets([joint.GetPath()])

    for token, limit_state, drive_state, joint_axis_state in axis_state:
        limit = UsdPhysics.LimitAPI.Apply(d6_prim, token)
        if "low" in limit_state:
            limit.CreateLowAttr().Set(limit_state["low"])
        if "high" in limit_state:
            limit.CreateHighAttr().Set(limit_state["high"])

        if drive_state:
            dst_drive = UsdPhysics.DriveAPI.Apply(d6_prim, token)
            if "damping" in drive_state:
                dst_drive.CreateDampingAttr().Set(drive_state["damping"])
            if "stiffness" in drive_state:
                dst_drive.CreateStiffnessAttr().Set(drive_state["stiffness"])
            if "max_force" in drive_state:
                dst_drive.CreateMaxForceAttr().Set(drive_state["max_force"])
            if "target_position" in drive_state:
                dst_drive.CreateTargetPositionAttr().Set(drive_state["target_position"])
            if "target_velocity" in drive_state:
                dst_drive.CreateTargetVelocityAttr().Set(drive_state["target_velocity"])
            if "type" in drive_state:
                dst_drive.CreateTypeAttr().Set(drive_state["type"])

        if joint_axis_state and token in _PHYSX_D6_JOINT_AXIS_TOKENS:
            if not d6_prim.HasAPI(PhysxSchema.JOINT_AXIS_API, token):
                d6_prim.ApplyAPI(PhysxSchema.JOINT_AXIS_API, token)
            for attr_name, attr_value in joint_axis_state.items():
                d6_prim.CreateAttribute(f"physxJointAxis:{token}:{attr_name}", Sdf.ValueTypeNames.Float).Set(attr_value)
        elif joint_axis_state:
            _logger.warning(
                f"Cannot preserve Newton joint tuning on translational D6 axis '{token}' at {primary_path}; "
                "OVPhysX supports PhysxJointAxisAPI only on rotX, rotY, and rotZ D6 axes"
            )

    if d6_prim.HasAPI(_NEWTON_JOINT_API):
        d6_prim.RemoveAPI(_NEWTON_JOINT_API)
    for attr_name in _NEWTON_JOINT_ATTRIBUTE_NAMES:
        attr = d6_prim.GetAttribute(attr_name)
        if attr and attr.IsValid() and attr.HasAuthoredValue():
            attr.Block()

    # Drop stale single-axis attrs at the edit target (no-op when those live
    # on a sublayer, which keeps the MuJoCo/Newton variants intact).
    edit_prim_spec = edit_layer.GetPrimAtPath(primary_path)
    if edit_prim_spec is not None:
        for prop_name in ("physics:axis", "physics:lowerLimit", "physics:upperLimit"):
            attr_spec = edit_prim_spec.attributes.get(prop_name)
            if attr_spec is not None:
                edit_prim_spec.RemoveProperty(attr_spec)

    # Deactivate every other joint; leaving any active re-triggers
    # over-constraining. Filter primary_path from both lists defensively.
    converted_joints = [j for j, _, _ in axis_assignments]
    joints_to_deactivate: list[Usd.Prim] = [
        j for j in converted_joints + list(dropped_joints) if j.GetPath() != primary_path
    ]
    for joint in joints_to_deactivate:
        override = stage.OverridePrim(joint.GetPath())
        override.SetActive(False)

    for joint, _, _ in axis_assignments:
        source_joint_remap[joint.GetPath()] = primary_path

    _restore_ancestor_specifiers(edit_layer, ancestor_snapshot)

    chain_names = ", ".join(j.GetName() for j in converted_joints)
    _logger.warning(
        f"Combined over-constrained joints [{chain_names}] between body pair "
        f"{list(body0)} -> {list(body1)} into PhysX D6 joint '{primary_path}'. "
        "MuJoCo/Newton variants retain the original per-DOF joints, so joint "
        "frames, limits, and gains may differ between variants and a control "
        "policy trained on one variant cannot be transferred directly to the other."
    )
    return True


def _rewrite_newton_mimic_joint_references(stage: Usd.Stage, source_joint_remap: dict[Sdf.Path, Sdf.Path]) -> int:
    """Redirect ``NewtonMimicAPI`` ``newton:mimicJoint`` targets to the D6 host.

    Args:
        stage: USD stage being edited.
        source_joint_remap: ``source_joint_path -> d6_joint_path`` populated
            by :func:`_convert_overconstrained_group_to_d6`.

    Returns:
        Number of mimic prims whose reference was rewritten.
    """
    if not source_joint_remap:
        return 0

    rewrites = 0
    for prim in stage.TraverseAll():
        if not prim.HasAPI("NewtonMimicAPI"):
            continue

        ref_rel = prim.GetRelationship("newton:mimicJoint")
        if not ref_rel or not ref_rel.IsValid():
            continue

        targets = list(ref_rel.GetTargets())
        new_targets: list[Sdf.Path] = []
        changed = False
        for target in targets:
            if target in source_joint_remap:
                new_targets.append(source_joint_remap[target])
                changed = True
            else:
                new_targets.append(target)

        if not changed:
            continue

        prim.CreateRelationship("newton:mimicJoint").SetTargets(new_targets)
        rewrites += 1
        _logger.info(
            f"Rewrote NewtonMimicAPI reference on {prim.GetPath()} to D6 "
            f"joint {new_targets} following over-constrained joint conversion"
        )

    return rewrites


@ovpc.profile(
    name="mjc_to_physx_conversion_utils.combine_overconstrained_joints_to_d6",
    category="isaacsim.asset.importer.utils",
    modes=ovpc.InstrumentationMode.NVTX,
)
def combine_overconstrained_joints_to_d6(stage: Usd.Stage) -> int:
    """Combine joints sharing the same body pair into a single PhysX D6 joint.

    For each ``(body0, body1)`` group with more than one joint the first
    joint is retyped to ``PhysicsJoint`` with per-axis ``LimitAPI`` and
    ``DriveAPI`` instances. Newton tuning from each source joint is
    translated to ``PhysxJointAxisAPI`` on matching rotational D6 axes;
    OVPhysX does not support that tuning on translational D6 axes. The
    source axes are resolved in both host joint frames, including coordinate
    signs. Unused axes are locked. Per-axis ``isaacsim:sourceJoint:<axis>``
    relationships retain the original source joint paths. The
    remaining joints are deactivated, and any
    ``NewtonMimicAPI`` ``newton:mimicJoint`` reference targeting them is
    redirected to the new D6 host. All authoring goes to the stage's
    current edit target, so the caller should set that to the PhysX
    overlay layer (e.g. ``payloads/Physics/physx.usda``) to keep
    MuJoCo/Newton variants untouched.

    Args:
        stage: USD stage to inspect for over-constrained joint groups.

    Returns:
        Number of joint groups that were combined into D6 joints.
    """
    converted_count = 0
    source_joint_remap: dict[Sdf.Path, Sdf.Path] = {}
    groups = _group_joints_by_body_pair(stage)
    for (body0, body1), joints in groups.items():
        if len(joints) < 2:
            continue
        if _convert_overconstrained_group_to_d6(stage, joints, body0, body1, source_joint_remap):
            converted_count += 1

    if source_joint_remap:
        _rewrite_newton_mimic_joint_references(stage, source_joint_remap)

    return converted_count


def combine_overconstrained_joints_in_physx_layer(physx_layer_path: str) -> int:
    """Run :func:`combine_overconstrained_joints_to_d6` against a standalone PhysX overlay layer.

    Assumes the PhysX layer sublayers the base physics layer (the asset
    transformer's ``physx.usda`` -> ``physics.usda`` layout). All edits
    are authored back into the PhysX layer only.

    Args:
        physx_layer_path: Path to the PhysX overlay layer file
            (typically ``payloads/Physics/physx.usda``).

    Returns:
        Number of joint groups combined, or 0 if the layer can't be opened.
    """
    if not os.path.exists(physx_layer_path):
        _logger.error(
            f"PhysX overlay layer not found at {physx_layer_path}; skipping D6 conversion. "
            "PhysX articulation over-constraining will NOT be corrected for this asset."
        )
        return 0

    physx_layer = Sdf.Layer.FindOrOpen(physx_layer_path)
    if physx_layer is None:
        _logger.error(
            f"Failed to open PhysX overlay layer at {physx_layer_path}; skipping D6 conversion. "
            "PhysX articulation over-constraining will NOT be corrected for this asset."
        )
        return 0

    stage = Usd.Stage.Open(physx_layer)
    if stage is None:
        _logger.error(f"Failed to open stage from PhysX overlay layer at {physx_layer_path}; skipping D6 conversion")
        return 0

    previous_target = stage.GetEditTarget()
    try:
        stage.SetEditTarget(stage.GetEditTargetForLocalLayer(physx_layer))
        converted = combine_overconstrained_joints_to_d6(stage)
    finally:
        stage.SetEditTarget(previous_target)

    if converted:
        physx_layer.Save()
    return converted
