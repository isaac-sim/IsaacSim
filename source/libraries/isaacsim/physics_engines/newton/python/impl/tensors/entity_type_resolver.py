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

"""Report the tensor entity types that can wrap a selection of prims on an OVStage stage."""

from __future__ import annotations

import ctypes
from collections.abc import Sequence
from typing import Any

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from isaacsim.physics_engines.runtime import count_applied_schemas_in_prim_range, have_applied_schemas, resolve_paths

_log = Logger("isaacsim.physics_engines.newton.impl.tensors")

#: API schemas that every selected prim must have for each entity type other than "articulation", in reporting order.
#: Newton takes any rigid body as a contact sensor, so "rigid-contact" needs no contact-report schema.
_ENTITY_TYPE_SCHEMAS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("rigid-body", ("PhysicsRigidBodyAPI",)),
    ("rigid-contact", ("PhysicsRigidBodyAPI",)),
    ("volume-deformable-body", ("OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI")),
    ("surface-deformable-body", ("OmniPhysicsDeformableBodyAPI", "OmniPhysicsSurfaceDeformableSimAPI")),
    ("deformable-material", ("OmniPhysicsDeformableMaterialAPI",)),
    ("sdf-shape", ("PhysicsCollisionAPI", "PhysxSDFMeshCollisionAPI")),
)

#: API schemas that make a prim, by itself, each entity type, as the tensor registry's schema rules: an articulation is
#: only the prim with PhysicsArticulationRootAPI, not a parent of one as ``resolve_entity_types`` also reports.
ENTITY_SCHEMA_RULES: list[tuple[str, list[str]]] = [
    ("articulation", ["PhysicsArticulationRootAPI"]),
    *((entity_type, list(schemas)) for entity_type, schemas in _ENTITY_TYPE_SCHEMAS),
]


def _get_ovstage_pointer(stage: Any) -> int:
    """Get the address of the native instance behind an OVStage ``Stage``.

    Args:
        stage: OVStage ``Stage``.

    Returns:
        Address of its ``ovstage_instance_t``.

    Raises:
        RuntimeError: If the stage has been destroyed.

    """
    address = ctypes.cast(stage._inst, ctypes.c_void_p).value
    if address is None:
        raise RuntimeError("The OVStage stage has been destroyed")
    return address


def _warn_prims_without_robot_schema(address: int, paths: list[str]) -> None:
    """Warn about the prims of an articulation selection that do not have ``IsaacRobotAPI`` applied.

    Such a prim or one of its descendants is an articulation root, but it may be a parent of the articulation instead
    of the articulation itself.

    Args:
        address: Address of the stage's ``ovstage_instance_t``.
        paths: Canonical paths of the selected prims.

    """
    robots = have_applied_schemas(address, paths, ["IsaacRobotAPI"]).numpy()
    missing_paths = [path for path, robot in zip(paths, robots, strict=True) if not robot]
    if not missing_paths:
        return
    listed_paths = ", ".join(f"'{path}'" for path in missing_paths)
    _log.warning(
        f"No IsaacRobotAPI found on {listed_paths}. Each of these prims, with its descendants, holds exactly one "
        "PhysicsArticulationRootAPI prim, so the selection is reported as an articulation, but it may not wrap one"
    )


def _is_articulation_selection(address: int, paths: list[str]) -> bool:
    """Report whether each prim, together with its descendants, holds exactly one articulation root.

    Warns about the prims without ``IsaacRobotAPI`` when the selection is an articulation.

    Args:
        address: Address of the stage's ``ovstage_instance_t``.
        paths: Canonical paths of the selected prims.

    Returns:
        Whether every prim, together with its descendants, holds exactly one ``PhysicsArticulationRootAPI`` prim.

    """
    root_counts = count_applied_schemas_in_prim_range(address, paths, ["PhysicsArticulationRootAPI"]).numpy()
    if not (root_counts == 1).all():
        return False
    _warn_prims_without_robot_schema(address, paths)
    return True


@ovpc.profile(
    name="entity_type_resolver.resolve_entity_types",
    category="isaacsim.physics_engines.newton",
    modes=ovpc.InstrumentationMode.NVTX,
)
def resolve_entity_types(stage: Any | None, paths: Sequence[str]) -> list[str]:
    """Report the Newton entity types whose view can wrap all the prims that a set of paths selects.

    The paths are resolved with :func:`isaacsim.physics_engines.runtime.resolve_paths`, and an entity type is reported
    when every resolved prim meets its rule:

    - ``"articulation"``: the prim, together with its descendants, holds exactly one prim with
      ``PhysicsArticulationRootAPI``. A prim with ``IsaacRobotAPI`` is an articulation. A prim without it is reported
      too, with a warning, since it may be an articulation asset without the robot schema or a parent of one.

    Every other entity type requires the API schemas listed on each prim:

    - ``"rigid-body"``: ``PhysicsRigidBodyAPI``.
    - ``"rigid-contact"``: ``PhysicsRigidBodyAPI``; Newton takes any rigid body as a contact sensor.
    - ``"volume-deformable-body"``: ``OmniPhysicsDeformableBodyAPI`` and ``OmniPhysicsVolumeDeformableSimAPI``.
    - ``"surface-deformable-body"``: ``OmniPhysicsDeformableBodyAPI`` and ``OmniPhysicsSurfaceDeformableSimAPI``.
    - ``"deformable-material"``: ``OmniPhysicsDeformableMaterialAPI``.
    - ``"sdf-shape"``: ``PhysicsCollisionAPI`` and ``PhysxSDFMeshCollisionAPI``.

    Args:
        stage: OVStage ``Stage`` that the simulation is attached to, or None when none is attached.
        paths: Prim paths or path patterns, as one selection.

    Returns:
        The entity types, in the order listed above; an empty list if no stage is attached, the paths select no prim,
        or no type can wrap them.

    Raises:
        ValueError: If a path segment is not a valid regular expression.

    """
    if stage is None:
        return []
    address = _get_ovstage_pointer(stage)
    existing_paths, _ = resolve_paths(
        address, [paths] if isinstance(paths, str) else list(paths), raise_on_mixed_paths=False
    )
    # A prim that several paths select is checked once, so that a selection that every prim matches takes one query.
    existing_paths = list(dict.fromkeys(existing_paths))
    if not existing_paths:
        return []
    entity_types = ["articulation"] if _is_articulation_selection(address, existing_paths) else []
    entity_types.extend(
        entity_type
        for entity_type, schemas in _ENTITY_TYPE_SCHEMAS
        if have_applied_schemas(address, existing_paths, schemas).numpy().all()
    )
    return entity_types
