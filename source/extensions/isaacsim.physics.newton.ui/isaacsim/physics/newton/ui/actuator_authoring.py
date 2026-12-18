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

"""Shared validation and USD authoring for actuator creation."""

import math
from typing import Any

from pxr import Sdf, Usd, UsdPhysics


def get_actuator_items() -> list[Any]:
    """Reuse the schemas, properties, and defaults from the existing Newton Add menu."""
    from isaacsim.physics.newton.ui.newton_widgets import newton_schema_menu_items

    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim("/Actuator", "NewtonActuator")
    return [
        item._replace(attributes=[spec for spec in item.attributes if spec.name != "newton:constEffort"])
        for item in newton_schema_menu_items
        if item.show_fn and item.show_fn(prim)
    ]


def find_articulation_joints(stage: Usd.Stage) -> dict[str, list[str]]:
    """Map editable articulation roots to movable joints using USD physics membership."""
    if stage is None:
        return {}
    descriptions = UsdPhysics.LoadUsdPhysicsFromRange(stage, [Sdf.Path.absoluteRootPath])
    paths, articulations = descriptions.get(UsdPhysics.ObjectType.Articulation, ([], []))
    result = {}
    for path, articulation in zip(paths, articulations):
        root = stage.GetPrimAtPath(path)
        if not articulation.isValid or not root or root.IsInstance() or root.IsInstanceProxy():
            continue
        joints = []
        for joint_path in articulation.articulatedJoints:
            if joint_path == Sdf.Path.emptyPath:
                continue
            prim = stage.GetPrimAtPath(joint_path)
            if not prim or prim.GetTypeName() not in ("PhysicsRevoluteJoint", "PhysicsPrismaticJoint"):
                continue
            joint = UsdPhysics.Joint(prim)
            if not joint.GetJointEnabledAttr().Get() or joint.GetExcludeFromArticulationAttr().Get():
                continue
            lower = prim.GetAttribute("physics:lowerLimit").Get()
            upper = prim.GetAttribute("physics:upperLimit").Get()
            if lower is not None and upper is not None and lower == upper:
                continue
            joints.append(str(joint_path))
        result[str(path)] = sorted(joints)
    return dict(sorted(result.items()))


def validate_destination(
    stage: Usd.Stage, root: str, target: str, name: str, articulations: dict | None = None
) -> Sdf.Path:
    """Require a supported articulation joint and a writable, unused actuator destination."""
    if stage is None:
        raise ValueError("Open a stage, then create or import an articulation.")
    if articulations is None:
        articulations = find_articulation_joints(stage)
    if not root or target not in articulations.get(root, []):
        raise ValueError("Create or import an articulation with a movable joint, then click Refresh.")
    if not Sdf.Path.IsValidIdentifier(name):
        raise ValueError("Enter a valid prim name: letters, numbers, and underscores; no leading number.")
    path = Sdf.Path(root).AppendChild("Actuators").AppendChild(name)
    scope = stage.GetPrimAtPath(path.GetParentPath())
    if scope and (scope.GetTypeName() != "Scope" or not scope.IsActive() or scope.IsInstance()):
        raise ValueError("The Actuators destination must be an editable, active Scope.")
    if stage.GetPrimAtPath(path):
        raise ValueError("That actuator name is already in use. Choose another name.")
    edit_target = stage.GetEditTarget()
    if not edit_target.GetLayer().permissionToEdit or edit_target.MapToSpecPath(path).isEmpty:
        raise ValueError("Choose a writable edit layer for this actuator.")
    return path


def author_actuator(stage: Usd.Stage, path: Sdf.Path, target: str, configuration: dict) -> Usd.Prim:
    """Apply the selected schemas and typed values to one actuator."""
    items = {item.schema: item for item in get_actuator_items()}
    prim = stage.DefinePrim(path, "NewtonActuator")
    for schema, values in configuration.items():
        specs = {spec.name: spec for spec in items[schema].attributes}
        prim.ApplyAPI(schema)
        for name, value in values.items():
            spec = specs[name]
            numbers = value if spec.typeName.isArray else [value] if spec.typeName == Sdf.ValueTypeNames.Float else []
            if any(
                math.isnan(v)
                or (not math.isfinite(v) and v != spec.default)
                or (math.isfinite(v) and abs(v) > 3.402823466e38)
                for v in numbers
            ):
                raise ValueError(f"{name.removeprefix('newton:')} must contain valid finite float32 values.")
            prim.GetAttribute(name).Set(value)
    prim.GetRelationship("newton:targets").SetTargets([target])
    return prim


def validate_configuration(configuration: dict) -> None:
    """Use Newton's parser and component validation without editing the user's stage."""
    from newton.actuators import parse_actuator_prim

    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim("/Joint", "PhysicsRevoluteJoint")
    prim = author_actuator(stage, Sdf.Path("/Actuator"), "/Joint", configuration)
    parsed = parse_actuator_prim(prim)
    for component, arguments in [(parsed.control_class, parsed.control_kwargs), *parsed.component_specs]:
        component.resolve_arguments(arguments)
