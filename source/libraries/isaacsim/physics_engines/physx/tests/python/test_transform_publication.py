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

"""Verify complete transform publication for standalone bodies and articulation links."""

from __future__ import annotations

from collections.abc import Iterator
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import ovstage
import pytest
from isaacsim.client.prims.physics import Articulation
from isaacsim.context.physics import make_physics_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import PythonParticipant, make_simulation
from isaacsim.usd.ovstage import borrow_stage
from isaacsim_test import SIMULATION_STAGE_HEADER

_PHYSICS = SIMULATION_STAGE_HEADER + """def PhysicsScene "Physics" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}
"""
_ARTICULATION = """
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Cube "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {
            double size = 0.1
            float physics:mass = 1
        }
        def Cube "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {
            double size = 0.1
            float physics:mass = 1
            def Xform "Marker"
            {
                double3 xformOp:translate = (0.05, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }
        }
        def PhysicsFixedJoint "Anchor"
        {
            rel physics:body1 = </Parent/Robot/Base>
            point3f physics:localPos0 = (5, 0, 0)
        }
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysicsDriveAPI:linear"])
        {
            rel physics:body0 = </Parent/Robot/Base>
            rel physics:body1 = </Parent/Robot/Link>
            uniform token physics:axis = "X"
            float physics:lowerLimit = -1
            float physics:upperLimit = 1
            float drive:linear:physics:stiffness = 100
            float drive:linear:physics:damping = 20
            float drive:linear:physics:maxForce = 100
        }
    }
}
"""
_RIGID = """
def Cube "Free" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (-5, 0, 2)
    double3 xformOp:scale = (2, 3, 4)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    def Xform "Marker"
    {
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""
_HEADER = np.dtype([(name, "<u8") for name in ("magic", "version", "generation", "base", "ordinal", "count")])
_ENTRY = np.dtype([("path", "<u8"), ("matrix", "<f8", (16,))])


def _require_hierarchy_model(stage: Any, model: str) -> None:
    """Skip an explicit model when the stage does not offer it.

    Args:
        stage: USD context with a populated OVStage stage.
        model: Requested hierarchy selection.
    """
    if model == "auto":
        return
    native = borrow_stage(stage.stage_pointer)
    try:
        available = {description.model_id for description in native.get_hierarchy_computation_models()}
        selected = (
            ovstage.HierarchyComputationModel.CPU_INCREMENTAL
            if model == "cpu"
            else ovstage.HierarchyComputationModel.GPU_INCREMENTAL
        )
        if selected not in available:
            pytest.skip(f"OVStage does not offer {model} incremental hierarchy evaluation")
    finally:
        native.destroy()


def _read_column(native: Any, dictionary: Any, path: str, name: str) -> tuple[np.ndarray, int]:
    """Copy one prim's latest column and its publication ordinal.

    Args:
        native: Borrowed native OVStage wrapper.
        dictionary: Path dictionary belonging to the stage.
        path: Prim path to read.
        name: Attribute name.

    Returns:
        Flattened column values and their recorded ordinal.
    """
    with dictionary.create_path_list_from_strings([path]) as path_list:
        with native.query_from_path_list(path_list) as query:
            with native.read_attributes(
                query, [dictionary.intern_token(name)], ovstage.OrdinalRange.latest(ovstage.ORDINAL_MAX)
            ) as read:
                read.wait()
                group = read.fetch_next()
                assert group is not None, (path, name)
                with group:
                    column = group.columns[0]
                    row = column.data_row_index(0)
                    value = column.array(row) if column.is_array else column.array(0)[row]
                    return np.array(value, copy=True).reshape(-1), int(column.ordinal)


@pytest.mark.parametrize("mode", ["mixed", "rigid_only", "articulation_only"])
@pytest.mark.parametrize("hierarchy_model", ["auto", "cpu", "gpu"])
def test_body_types_publish_complete_poses_and_journal(mode: str, hierarchy_model: str) -> None:
    """Publish both body types completely and preserve the single-type paths.

    Args:
        mode: Whether the scene contains standalone bodies, articulation links, or both.
        hierarchy_model: World-transform computation model to use.
    """
    config = PhysicsConfig()
    config.hierarchy_computation_model = hierarchy_model
    has_rigid = mode != "articulation_only"
    has_articulation = mode != "rigid_only"
    scene = _PHYSICS + (_RIGID if has_rigid else "") + (_ARTICULATION if has_articulation else "")
    bodies = (["/Free"] if has_rigid else []) + (
        ["/Parent/Robot/Base", "/Parent/Robot/Link"] if has_articulation else []
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    joint_positions: list[float] = []

    def drive_articulation(_: Any) -> Iterator[None]:
        """Command the link after each completed physics step.

        Yields:
            Control to the next scheduled physics step.
        """
        robot = Articulation(make_physics_context(), "/Parent/Robot")
        while True:
            robot.set_dof_position_targets(np.array([[0.5]], dtype=np.float32))
            joint_positions.append(float(robot.get_dof_positions().numpy().reshape(-1)[0]))
            yield

    try:
        _require_hierarchy_model(stage, hierarchy_model)
        with make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(config), position=2)
            if has_articulation:
                simulation.attach_participant("control", PythonParticipant(drive_articulation), position=3)
            simulation.step_to(1)
            native = borrow_stage(stage.stage_pointer)
            try:
                with ovstage.PathDictionary(native) as dictionary:
                    initial_resets = {
                        body: _read_column(native, dictionary, body, "omni:resetXformStack")[1] for body in bodies
                    }
                    simulation.step_to(250_000_000)
                    matrices: dict[str, np.ndarray] = {}
                    for body in bodies:
                        world, world_ordinal = _read_column(native, dictionary, body, "omni:fabric:worldMatrix")
                        local, local_ordinal = _read_column(native, dictionary, body, "omni:xform")
                        reset, reset_ordinal = _read_column(native, dictionary, body, "omni:resetXformStack")
                        matrices[body] = world.reshape(4, 4)
                        np.testing.assert_allclose(local, world, atol=1e-9)
                        assert bool(reset[0])
                        assert reset_ordinal == initial_resets[body]
                        assert reset_ordinal < local_ordinal
                        assert world_ordinal <= local_ordinal

                    for body, offset in ([("/Free", 1.0)] if has_rigid else []) + (
                        [("/Parent/Robot/Link", 0.05)] if has_articulation else []
                    ):
                        marker, _ = _read_column(native, dictionary, body + "/Marker", "omni:fabric:worldMatrix")
                        marker_local = np.eye(4)
                        marker_local[3, 0] = offset
                        np.testing.assert_allclose(marker.reshape(4, 4), marker_local @ matrices[body], atol=1e-6)
                    if has_rigid:
                        assert 1.4 < matrices["/Free"][3, 2] < 2.0
                        np.testing.assert_allclose(np.linalg.norm(matrices["/Free"][:3, :3], axis=1), [2, 3, 4])
                    if has_articulation:
                        assert joint_positions[-1] > 0.05
                        separation = matrices["/Parent/Robot/Link"][3, 0] - matrices["/Parent/Robot/Base"][3, 0]
                        assert separation == pytest.approx(joint_positions[-1], abs=1e-4)

                    payload, journal_ordinal = _read_column(
                        native, dictionary, "/_IsaacSimTransformJournal", "omni:isaac:transformJournal"
                    )
                    assert payload.dtype == np.uint8
                    header = payload[: _HEADER.itemsize].view(_HEADER)[0]
                    entries = payload[_HEADER.itemsize :].view(_ENTRY)
                    assert header["magic"] == 0x4A4E525458465349 and header["version"] == 1
                    assert header["count"] == len(bodies) == len(entries)
                    assert header["ordinal"] == journal_ordinal
                    journal = {
                        dictionary.path_to_string(ovstage.PrimPath(int(entry["path"]))): entry["matrix"]
                        for entry in entries
                    }
                    assert set(journal) == set(bodies)
                    for body in bodies:
                        np.testing.assert_allclose(journal[body].reshape(4, 4), matrices[body], atol=1e-9)
                        assert _read_column(native, dictionary, body, "omni:xform")[1] == journal_ordinal
            finally:
                native.destroy()
            simulation.stop()
    finally:
        stage.close()


@pytest.mark.parametrize("hierarchy_model", ["auto", "cpu", "gpu"])
def test_sleeping_body_is_republished_with_a_complete_journal(hierarchy_model: str) -> None:
    """Keep a sleeping body's publication current with the configured hierarchy model.

    Args:
        hierarchy_model: World-transform computation model selected for the participant.
    """
    config = PhysicsConfig()
    config.hierarchy_computation_model = hierarchy_model
    # startsAsleep is the standard USD rigid-body flag. With no gravity, contacts, or controls, the body has no
    # reason to wake, so an ACTIVE-only output query would omit it instead of publishing a complete snapshot.
    scene = _PHYSICS.replace("float physics:gravityMagnitude = 9.81", "float physics:gravityMagnitude = 0")
    scene += _RIGID.replace(
        "    float physics:mass = 1\n", "    float physics:mass = 1\n    uniform bool physics:startsAsleep = true\n"
    )
    expected = np.diag([2.0, 3.0, 4.0, 1.0])
    expected[3, :3] = [-5.0, 0.0, 2.0]
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        _require_hierarchy_model(stage, hierarchy_model)
        with make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(config), position=1)
            simulation.step_to(1)
            native = borrow_stage(stage.stage_pointer)
            try:
                with ovstage.PathDictionary(native) as dictionary:
                    initial_reset, reset_ordinal = _read_column(native, dictionary, "/Free", "omni:resetXformStack")
                    assert bool(initial_reset[0])
                    _, previous_pose_ordinal = _read_column(native, dictionary, "/Free", "omni:xform")
                    _, previous_journal_ordinal = _read_column(
                        native, dictionary, "/_IsaacSimTransformJournal", "omni:isaac:transformJournal"
                    )
                    for target in (100_000_000, 250_000_000, 500_000_000):
                        simulation.step_to(target)
                        local, pose_ordinal = _read_column(native, dictionary, "/Free", "omni:xform")
                        world, _ = _read_column(native, dictionary, "/Free", "omni:fabric:worldMatrix")
                        reset, latest_reset_ordinal = _read_column(native, dictionary, "/Free", "omni:resetXformStack")
                        np.testing.assert_array_equal(local.reshape(4, 4), expected)
                        np.testing.assert_array_equal(world.reshape(4, 4), expected)
                        assert pose_ordinal > previous_pose_ordinal
                        assert bool(reset[0]) and latest_reset_ordinal == reset_ordinal

                        payload, journal_ordinal = _read_column(
                            native, dictionary, "/_IsaacSimTransformJournal", "omni:isaac:transformJournal"
                        )
                        header = payload[: _HEADER.itemsize].view(_HEADER)[0]
                        entries = payload[_HEADER.itemsize :].view(_ENTRY)
                        assert header["magic"] == 0x4A4E525458465349 and header["version"] == 1
                        assert header["count"] == len(entries) == 1
                        assert dictionary.path_to_string(ovstage.PrimPath(int(entries[0]["path"]))) == "/Free"
                        np.testing.assert_array_equal(entries[0]["matrix"].reshape(4, 4), expected)
                        assert journal_ordinal > previous_journal_ordinal
                        assert header["ordinal"] == journal_ordinal == pose_ordinal
                        previous_pose_ordinal = pose_ordinal
                        previous_journal_ordinal = journal_ordinal
            finally:
                native.destroy()
            simulation.stop()
    finally:
        stage.close()
