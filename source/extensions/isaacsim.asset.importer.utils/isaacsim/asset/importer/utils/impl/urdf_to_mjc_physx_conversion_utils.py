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

"""Utilities for converting URDF joint and actuator data to shared physics schemas."""

from __future__ import annotations

import importlib
import math
from functools import cache

import carb
import carb.profiler
from pxr import Plug, Sdf, Usd, UsdGeom, UsdPhysics

from .physx_types import PhysxAttr

_NEWTON_JOINT_API = "NewtonJointAPI"
_PHYSX_JOINT_API = "PhysxJointAPI"


def _author_newton_joint_attr_if_missing(joint: Usd.Prim, name: str, value: float | None) -> None:
    """Author a Newton joint attribute when it has no authored value.

    Args:
        joint: Joint prim to update.
        name: Newton joint attribute name.
        value: Value to author, or None to leave the joint unchanged.
    """
    if value is None:
        return
    attr = joint.GetAttribute(name)
    if attr and attr.IsValid() and attr.HasAuthoredValue():
        return
    if not joint.HasAPI(_NEWTON_JOINT_API):
        joint.ApplyAPI(_NEWTON_JOINT_API)
    joint.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(value)


def _has_raw_applied_schema(prim: Usd.Prim, schema_name: str) -> bool:
    """Check raw applied-schema metadata without requiring schema registration.

    Args:
        prim: Prim whose metadata to inspect.
        schema_name: Applied schema identifier to find.

    Returns:
        Whether the composed ``apiSchemas`` metadata contains the identifier.
    """
    api_schemas = prim.GetMetadata("apiSchemas")
    if not isinstance(api_schemas, Sdf.TokenListOp):
        return False
    return schema_name in {str(item) for item in api_schemas.GetAppliedItems()}


@cache
def _ensure_schema_registered(plugin_name: str, module_name: str) -> None:
    """Import a schema provider and verify that it registered its plugin.

    Args:
        plugin_name: Name of the plugin to verify.
        module_name: Python module that provides the plugin.

    Raises:
        ImportError: If a schema provider or one of its dependencies cannot be imported.
        RuntimeError: If a required plugin remains unavailable after its provider is imported.
    """
    importlib.import_module(module_name)
    registry = Plug.Registry()
    if not registry.GetPluginWithName(plugin_name):
        raise RuntimeError(f"Failed to register the '{plugin_name}' USD schema plugin from {module_name}.")


def _ensure_mjc_schemas_registered() -> None:
    """Register Newton and MuJoCo schema plugins before querying their definitions.

    Raises:
        ImportError: If a schema provider or one of its dependencies cannot be imported.
        RuntimeError: If a required plugin remains unavailable after its provider is imported.
    """
    _ensure_schema_registered("newton", "newton_usd_schemas")
    _ensure_schema_registered("mjcPhysics", "mujoco_usd_converter")


try:
    _ensure_mjc_schemas_registered()
except ModuleNotFoundError as error:
    if error.name != "mujoco_usd_converter":
        raise


def _resolve_actuator_path(stage: Usd.Stage, scope_path: Sdf.Path | str, joint: Usd.Prim) -> Sdf.Path:
    """Return a collision-free actuator prim path for ``joint`` under ``scope_path``.

    Actuators live in a flat scope, but joint leaf names are not unique across a
    hierarchy (for example ``/robot/arm/joint1`` and ``/robot/leg/joint1``). Prefer
    ``<joint_leaf>_actuator``; if that path already belongs to a different joint,
    fall back to a name derived from the joint's full path (and warn) so no actuator
    is silently dropped or overwritten. Reusing the path of this joint's own
    actuator keeps re-runs idempotent.

    Args:
        stage: Stage used by the test.
        scope_path: Path to the USD scope.
        joint: Joint prim to configure.

    Returns:
        The resulting value.
    """
    scope = scope_path if isinstance(scope_path, Sdf.Path) else Sdf.Path(str(scope_path))

    def _targets_joint(prim: Usd.Prim) -> bool:
        rel = prim.GetRelationship("mjc:target")
        return bool(rel) and joint.GetPath() in rel.GetTargets()

    preferred = scope.AppendChild(f"{joint.GetName()}_actuator")
    existing = stage.GetPrimAtPath(preferred)
    if not existing.IsValid() or _targets_joint(existing):
        return preferred

    unique_leaf = joint.GetPath().pathString.strip("/").replace("/", "_") + "_actuator"
    candidate = scope.AppendChild(unique_leaf)
    suffix = 1
    while True:
        prim = stage.GetPrimAtPath(candidate)
        if not prim.IsValid():
            break
        if _targets_joint(prim):
            # This joint already owns the uniquified actuator: reuse it silently.
            return candidate
        candidate = scope.AppendChild(f"{unique_leaf}_{suffix}")
        suffix += 1
    carb.log_warn(
        f"MjcActuator name collision at {preferred} for joint {joint.GetPath()}; "
        f"using unique name {candidate} to avoid overwriting another joint's actuator"
    )
    return candidate


def convert_joints_attributes(stage: Usd.Stage) -> None:
    """Convert joint properties and create MuJoCo actuators.

    Args:
        stage: USD stage to update with MJCF attributes.
    """
    _ensure_mjc_schemas_registered()

    default_prim_path = stage.GetDefaultPrim().GetPath()
    scope_path = default_prim_path.AppendChild("Physics")

    if not stage.GetPrimAtPath(scope_path).IsValid():
        UsdGeom.Scope.Define(stage, scope_path)

    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            # Apply MjcJointAPI schema to the joint
            if "MjcJointAPI" not in prim.GetAppliedSchemas():
                prim.ApplyAPI("MjcJointAPI")
            convert_urdf_to_physx(prim)
            create_mjc_actuator_from_physics(prim, stage, scope_path)
            convert_physx_to_mjc(prim)


@carb.profiler.profile(zone_name="urdf_to_mjc_physx_conversion_utils.convert_urdf_to_physx")
def convert_urdf_to_physx(joint: Usd.Prim) -> None:
    """Convert URDF attributes to shared physics schemas.

    Args:
        joint: Joint prim.

    Raises:
        ValueError: If the input joint prim is invalid.
    """
    if not joint.IsValid():
        raise ValueError(f"URDF joint prim not found at path: {joint.GetPath()}")

    joint_type: str | None = None
    if joint.IsA(UsdPhysics.RevoluteJoint):
        joint_type = "angular"
    elif joint.IsA(UsdPhysics.PrismaticJoint):
        joint_type = "linear"
    else:
        return

    _ensure_mjc_schemas_registered()

    if joint.HasAPI(UsdPhysics.DriveAPI, joint_type):
        drive_api = UsdPhysics.DriveAPI(joint, joint_type)
    else:
        drive_api = UsdPhysics.DriveAPI.Apply(joint, joint_type)

    # Set joint limits
    joint_limits = (
        joint.GetAttribute("urdf:limit:effort").Get() if joint.GetAttribute("urdf:limit:effort").IsValid() else None
    )

    if joint_limits:
        if joint_limits < 0:
            carb.log_warn(
                f"Invalid joint limits {joint_limits} for joint {joint.GetPath()}, will be set to 0 "
                "(unrestricted force)"
            )
            joint_limits = 0
        drive_api.CreateMaxForceAttr().Set(joint_limits)

    damping = (
        joint.GetAttribute("urdf:dynamics:damping").Get()
        if joint.GetAttribute("urdf:dynamics:damping").IsValid()
        else None
    )

    _author_newton_joint_attr_if_missing(joint, "newton:damping", damping)

    friction = (
        joint.GetAttribute("urdf:dynamics:friction").Get()
        if joint.GetAttribute("urdf:dynamics:friction").IsValid()
        else None
    )

    _author_newton_joint_attr_if_missing(joint, "newton:friction", friction)

    target_position = (
        joint.GetAttribute("urdf:calibration:reference_position").Get()
        if joint.GetAttribute("urdf:calibration:reference_position").IsValid()
        else None
    )

    if target_position:
        drive_api.CreateTargetPositionAttr().Set(target_position)


def create_mjc_actuator_from_physics(joint: Usd.Prim, stage: Usd.Stage, path: Sdf.Path | str) -> Usd.Prim | None:
    """Create or update an MJCF actuator from a joint's physics drive.

    Convert revolute drive gains from per-degree USD units to per-radian MuJoCo
    units. Preserve position drives with zero damping. Set the actuator gear to
    ``[1, 0, 0, 0, 0, 0]``, including when reusing an existing actuator, because
    the drive gains and force limit already include transmission effects.
    Disable control limits and activation dynamics, and replace force limits
    with the drive's current limit when updating an actuator.
    Preserve an existing actuator unchanged when the drive gains cannot define
    a position or velocity servo, including when both gains are zero.

    Args:
        joint: USD joint prim.
        stage: USD stage to update with MJCF attributes.
        path: Path to the MJCF actuator scope.

    Returns:
        The created, updated, or preserved MJCF actuator prim, or ``None`` for unsupported joint types.

    Raises:
        ValueError: If the input joint prim is invalid.
    """
    if not joint.IsValid():
        raise ValueError(f"URDF joint prim not found at path: {joint.GetPath()}")

    joint_type: str | None = None
    if joint.IsA(UsdPhysics.RevoluteJoint):
        joint_type = "angular"
    elif joint.IsA(UsdPhysics.PrismaticJoint):
        joint_type = "linear"
    else:
        return None

    _ensure_mjc_schemas_registered()

    if joint.HasAPI(UsdPhysics.DriveAPI, joint_type):
        drive_api = UsdPhysics.DriveAPI(joint, joint_type)
    else:
        drive_api = UsdPhysics.DriveAPI.Apply(joint, joint_type)

    stiffness = drive_api.GetStiffnessAttr().Get() if drive_api.GetStiffnessAttr().IsValid() else 0
    damping = drive_api.GetDampingAttr().Get() if drive_api.GetDampingAttr().IsValid() else 0
    if joint_type == "angular":
        stiffness = math.degrees(stiffness)
        damping = math.degrees(damping)

    actuator_path = _resolve_actuator_path(stage, path, joint)
    existing_actuator = stage.GetPrimAtPath(actuator_path)
    if existing_actuator.IsValid() and not ((stiffness > 0 and damping >= 0) or (damping > 0 and stiffness == 0)):
        carb.log_warn(
            f"Drive gains on joint {joint.GetPath()} cannot define a position or velocity servo; "
            f"preserving existing actuator {actuator_path}"
        )
        return existing_actuator

    mjc_actuator = stage.DefinePrim(actuator_path, "MjcActuator")
    mjc_actuator.CreateRelationship("mjc:target", custom=False).SetTargets([joint.GetPath()])
    mjc_actuator.CreateAttribute("mjc:gear", Sdf.ValueTypeNames.DoubleArray).Set([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    mjc_actuator.CreateAttribute("mjc:ctrlLimited", Sdf.ValueTypeNames.Token).Set("false")
    mjc_actuator.CreateAttribute("mjc:dynType", Sdf.ValueTypeNames.Token).Set("none")

    max_force = drive_api.GetMaxForceAttr().Get() if drive_api.GetMaxForceAttr().IsValid() else None
    force_limited = max_force is not None and math.isfinite(max_force)
    mjc_actuator.CreateAttribute("mjc:forceLimited", Sdf.ValueTypeNames.Token).Set("true" if force_limited else "false")
    mjc_actuator.CreateAttribute("mjc:forceRange:max", Sdf.ValueTypeNames.Float).Set(
        max_force if force_limited else 0.0
    )
    mjc_actuator.CreateAttribute("mjc:forceRange:min", Sdf.ValueTypeNames.Float).Set(
        -max_force if force_limited else 0.0
    )

    # position control
    # "gainprm" = [kp, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    # "biasprm" = [0, -kp, -kd, 0, 0, 0, 0, 0, 0, 0]
    # stiffness = kp
    # damping = kd

    if stiffness > 0 and damping >= 0:
        gain_prm = [stiffness, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        bias_prm = [0, -stiffness, -damping, 0, 0, 0, 0, 0, 0, 0]
        mjc_actuator.CreateAttribute("mjc:gainPrm", Sdf.ValueTypeNames.FloatArray).Set(gain_prm)
        mjc_actuator.CreateAttribute("mjc:biasPrm", Sdf.ValueTypeNames.FloatArray).Set(bias_prm)
        mjc_actuator.CreateAttribute("mjc:gainType", Sdf.ValueTypeNames.String).Set("fixed")
        mjc_actuator.CreateAttribute("mjc:biasType", Sdf.ValueTypeNames.String).Set("affine")

    # velocity control
    # "gainprm" = [kd, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    # "biasprm" = [0, 0, -kd, 0, 0, 0, 0, 0, 0, 0]
    # stiffness = 0
    # damping = kd

    elif damping > 0 and stiffness == 0:
        gain_prm = [damping, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        bias_prm = [0, 0, -damping, 0, 0, 0, 0, 0, 0, 0]
        mjc_actuator.CreateAttribute("mjc:gainPrm", Sdf.ValueTypeNames.FloatArray).Set(gain_prm)
        mjc_actuator.CreateAttribute("mjc:biasPrm", Sdf.ValueTypeNames.FloatArray).Set(bias_prm)
        mjc_actuator.CreateAttribute("mjc:gainType", Sdf.ValueTypeNames.String).Set("fixed")
        mjc_actuator.CreateAttribute("mjc:biasType", Sdf.ValueTypeNames.String).Set("affine")

    else:
        carb.log_warn(
            f"Stiffness and damping not available joint {joint.GetPath()}, actuator will be created without gain "
            "parameters"
        )

    return mjc_actuator


@carb.profiler.profile(zone_name="urdf_to_mjc_physx_conversion_utils.convert_physx_to_mjc")
def convert_physx_to_mjc(joint: Usd.Prim, *, author_reference: bool = True) -> None:
    """Convert joint tuning to Newton and optionally author an MJCF reference.

    Args:
        joint: PhysX joint prim.
        author_reference: When True, copy the drive ``targetPosition`` to ``mjc:ref`` unchanged. ``mjc:ref`` is the
            joint zero point (radians or meters), not a drive target, and an angular ``targetPosition`` is in
            degrees, so the copy is only correct when the target is zero. Pass False to leave ``mjc:ref`` unset.

    Raises:
        ValueError: If the input joint prim is invalid.
    """
    if not joint.IsValid():
        raise ValueError(f"PhysX joint prim not found at path: {joint.GetPath()}")

    if joint.IsA(UsdPhysics.RevoluteJoint):
        joint_type = "angular"
    elif joint.IsA(UsdPhysics.PrismaticJoint):
        joint_type = "linear"
    else:
        return

    _ensure_mjc_schemas_registered()

    if joint.HasAPI(UsdPhysics.DriveAPI, joint_type):
        drive_api = UsdPhysics.DriveAPI(joint, joint_type)

        target_position = (
            drive_api.GetTargetPositionAttr().Get() if drive_api.GetTargetPositionAttr().IsValid() else None
        )
        if author_reference and target_position:
            joint.CreateAttribute("mjc:ref", Sdf.ValueTypeNames.Float).Set(target_position)

    mappings = (
        (PhysxAttr.JOINT_FRICTION, "newton:friction"),
        (PhysxAttr.JOINT_ARMATURE, "newton:armature"),
        (PhysxAttr.JOINT_MAX_VELOCITY, "newton:velocityLimit"),
    )
    has_legacy_schema = _has_raw_applied_schema(joint, _PHYSX_JOINT_API)
    authored_legacy_attrs = []
    for physx_attr, newton_attr_name in mappings:
        attr = joint.GetAttribute(physx_attr.name)
        if not (attr and attr.IsValid() and attr.HasAuthoredValue()):
            continue
        authored_legacy_attrs.append(attr)
        _author_newton_joint_attr_if_missing(joint, newton_attr_name, attr.Get())

    if has_legacy_schema:
        joint.RemoveAppliedSchema(_PHYSX_JOINT_API)
    for attr in authored_legacy_attrs:
        attr.Block()
