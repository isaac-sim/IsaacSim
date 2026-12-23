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

"""Validate path resolution and entity-type classification on an OVStage stage."""

from __future__ import annotations

import os
import sys
from collections.abc import Iterator
from typing import Any

import pytest
from isaacsim.physics_engines.newton.impl.tensors import entity_type_resolver
from isaacsim.physics_engines.newton.impl.tensors.entity_type_resolver import resolve_entity_types
from isaacsim.physics_engines.runtime import setup

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.append(_TENSORS_DIR)

from _legacy_runner import cpu_device, run_scenario  # noqa: E402
from common.entity_type_resolver import EntityTypeResolverCommon  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER, simulation_stage_header

_SCENE = simulation_stage_header(defaultPrim="World") + """
def Xform "World"
{
    def Xform "Robot_0" (prepend apiSchemas = ["IsaacRobotAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
    def Xform "Robot_1" (prepend apiSchemas = ["IsaacRobotAPI", "PhysicsArticulationRootAPI"]) {}
    def Xform "Bare"
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
    def Xform "Hollow" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    def Xform "Twin" (prepend apiSchemas = ["IsaacRobotAPI"])
    {
        def Xform "Left" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
        def Xform "Right" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
    }
    def Xform "Body_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysxContactReportAPI"]) {}
    def Xform "Body_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Body_10" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        def Xform "Robot_0" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
    }
    def Mesh "Sdf" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxSDFMeshCollisionAPI"]) {}
    def Mesh "Collider" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {}
    def Mesh "Volume" (prepend apiSchemas = ["OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI"]) {}
    def Mesh "Surface" (prepend apiSchemas = ["OmniPhysicsDeformableBodyAPI", "OmniPhysicsSurfaceDeformableSimAPI"]) {}
    def Material "Material" (prepend apiSchemas = ["OmniPhysicsDeformableMaterialAPI"]) {}
    def Xform "Plain" {}
}
"""


class _RecordingLogger(list):
    """Record the warning messages that the resolver logs."""

    def warning(self, message: str) -> None:
        """Record a warning message.

        Args:
            message: Message to record.

        """
        self.append(message)


@pytest.fixture(scope="module")
def stage() -> Iterator[Any]:
    """Yield an OVStage stage populated with one prim per entity kind."""
    setup()
    import ovnewton
    import ovstage

    with ovstage.Stage("newton-entity-type-resolver") as populated:
        # Newton's physics population and the rendering domain together record every prim's applied schemas, as on a
        # simulation's stage.
        ovstage.population.open_usd_from_string_with_desc(
            populated,
            _SCENE,
            ordinal=1,
            descs=[ovnewton.population_desc(), ovstage.population.Desc(domains=ovstage.PopulationDomain.RENDERING)],
            time=0.0,
        )
        populated.advance_write_floor(1).wait()
        yield populated


class TestResolveEntityTypes:
    """Verify the schema rules of each Newton entity type."""

    @pytest.mark.parametrize(
        ("paths", "expected"),
        [
            (["/World/Robot_.*"], ["articulation"]),
            (["/World/Robot_0/Base"], ["articulation"]),
            (["/World/Bare"], ["articulation"]),
            (["/World/Hollow"], []),
            (["/World/Twin"], []),
            (["/World/Robot_0", "/World/Hollow"], []),
            (["/World"], []),
            # A prim and its own articulation root are each counted on their own, so the selection is accepted.
            (["/World/Robot_0", "/World/Robot_0/Base"], ["articulation"]),
            (["/World/Body_1"], ["rigid-body", "rigid-contact"]),
            (["/World/Body_[0-9]"], ["rigid-body", "rigid-contact"]),
            (["/World/Body_0", "/World/Body_1"], ["rigid-body", "rigid-contact"]),
            (["/World/Body_1", "/World/Body_[0-9]"], ["rigid-body", "rigid-contact"]),
            (["/World/Body_1", "/World/Missing"], ["rigid-body", "rigid-contact"]),
            (["/World/Volume"], ["volume-deformable-body"]),
            (["/World/Surface"], ["surface-deformable-body"]),
            (["/World/Material"], ["deformable-material"]),
            (["/World/Sdf"], ["sdf-shape"]),
            (["/World/Collider"], []),
            (["/World/Robot_0", "/World/Body_1"], []),
            (["/World/.*"], []),
            (["/World/Plain"], []),
            (["/World/Missing"], []),
            ([], []),
        ],
    )
    def test_entity_types(self, stage: Any, paths: list[str], expected: list[str]) -> None:
        """Verify that a type is reported only when every selected prim has its schemas."""
        assert resolve_entity_types(stage, paths) == expected

    def test_articulation_without_robot_schema_warns(self, stage: Any, monkeypatch: pytest.MonkeyPatch) -> None:
        """Verify that one warning names every articulation prim without IsaacRobotAPI, and only those."""
        warnings = _RecordingLogger()
        monkeypatch.setattr(entity_type_resolver, "_log", warnings)

        assert resolve_entity_types(stage, ["/World/Robot_.*"]) == ["articulation"]
        assert warnings == []

        selection = ["/World/Robot_1", "/World/Bare", "/World/Robot_0/Base"]
        assert resolve_entity_types(stage, selection) == ["articulation"]
        assert len(warnings) == 1
        assert "'/World/Bare'" in warnings[0]
        assert "'/World/Robot_0/Base'" in warnings[0]
        assert "/World/Robot_1" not in warnings[0]

        assert resolve_entity_types(stage, ["/World/Hollow"]) == []
        assert len(warnings) == 1

    def test_invalid_regular_expression_is_rejected(self, stage: Any) -> None:
        """Verify that an invalid segment expression raises instead of reporting no type."""
        with pytest.raises(ValueError, match="Invalid regular expression"):
            resolve_entity_types(stage, ["/World/Robot_("])

    def test_single_path_string(self, stage: Any) -> None:
        """Verify that a bare path string is treated as one path, not as a sequence of characters."""
        assert resolve_entity_types(stage, "/World/Body_1") == ["rigid-body", "rigid-contact"]

    def test_no_type_without_attached_stage(self) -> None:
        """Verify that a simulation without an attached stage reports no type."""
        assert resolve_entity_types(None, ["/World/Robot_0"]) == []

    def test_native_schema_edits_update_entity_types(self) -> None:
        """Keep classification consistent with schema removal, preservation, and reapplication."""
        from isaacsim.context.usd import Backend, make_usd_context
        from isaacsim.usd.ovstage import borrow_stage

        context = make_usd_context(Backend.OVSTAGE)
        context.create_from_string(
            SIMULATION_STAGE_HEADER
            + 'def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}\n'
        )
        try:
            with borrow_stage(context.stage_pointer) as native:
                assert resolve_entity_types(native, ["/Body"]) == ["articulation", "rigid-body", "rigid-contact"]
                assert context.remove_api("/Body", "PhysicsRigidBodyAPI") == [True]
                assert context.has_api("/Body", "PhysicsRigidBodyAPI") == [False]
                assert resolve_entity_types(native, ["/Body"]) == ["articulation"]
                assert context.remove_api("/Body", "PhysicsArticulationRootAPI") == [True]
                assert resolve_entity_types(native, ["/Body"]) == []
                assert context.apply_api("/Body", "PhysicsRigidBodyAPI") == [True]
                assert resolve_entity_types(native, ["/Body"]) == ["rigid-body", "rigid-contact"]
        finally:
            context.close()

    def test_native_schema_edit_applies_only_to_the_edited_prim(self) -> None:
        """Keep each prim's schemas when a later edit replaces another prim's schemas under one pattern."""
        from isaacsim.context.usd import Backend, make_usd_context
        from isaacsim.usd.ovstage import borrow_stage

        context = make_usd_context(Backend.OVSTAGE)
        context.create_from_string(
            SIMULATION_STAGE_HEADER
            + 'def Cube "Body_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}\n'
            'def Cube "Body_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}\n'
        )
        try:
            with borrow_stage(context.stage_pointer) as native:
                both = ["articulation", "rigid-body", "rigid-contact"]
                assert resolve_entity_types(native, ["/Body_.*"]) == both
                assert context.remove_api("/Body_0", "PhysicsRigidBodyAPI") == [True]
                assert resolve_entity_types(native, ["/Body_.*"]) == ["articulation"]
                assert resolve_entity_types(native, ["/Body_0"]) == ["articulation"]
                assert resolve_entity_types(native, ["/Body_1"]) == both
                assert resolve_entity_types(native, ["/Body_1", "/Body_0"]) == ["articulation"]
                assert context.apply_api("/Body_0", "PhysicsRigidBodyAPI") == [True]
                assert resolve_entity_types(native, ["/Body_.*"]) == both
                assert context.remove_api("/Body_1", "PhysicsArticulationRootAPI") == [True]
                assert resolve_entity_types(native, ["/Body_0"]) == both
                assert resolve_entity_types(native, ["/Body_.*"]) == ["rigid-body", "rigid-contact"]
                assert context.apply_api("/Body_1", "PhysicsArticulationRootAPI") == [True]
                assert resolve_entity_types(native, ["/Body_.*"]) == both
        finally:
            context.close()


@pytest.mark.usefixtures("newton_solver")
class TestEntityTypeResolverScenario:
    """Validate that the physics manager classifies paths on the attached stage."""

    def test_entity_type_resolver_newton_cc(self) -> None:
        """Check rigid-body and rigid-contact classification on the Newton CPU pipeline."""
        run_scenario(self, EntityTypeResolverCommon, "newton", cpu_device())


def test_schema_rules_name_each_entity_type_by_the_prim_alone() -> None:
    """Register an articulation as only its root prim, and every other entity type by the schemas the resolver uses."""
    rules = dict(entity_type_resolver.ENTITY_SCHEMA_RULES)
    assert len(rules) == len(entity_type_resolver.ENTITY_SCHEMA_RULES)
    assert rules["articulation"] == ["PhysicsArticulationRootAPI"]
    for entity_type, schemas in entity_type_resolver._ENTITY_TYPE_SCHEMAS:
        assert rules[entity_type] == list(schemas)
