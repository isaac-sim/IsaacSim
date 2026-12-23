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

"""Call the client setters of fields that PhysX does not take while it simulates them.

PhysX reports the drive types of an articulation's DOFs but does not accept them, so a write of them is refused once
PhysX serves the articulation. No engine serves rigid-body densities: a density is an authored stage value that PhysX
reads when it creates a body. While the simulation is paused, a write of one reaches the stage and leaves the simulated
mass unchanged. While it runs, a local context treats the field as engine data, so a write from outside a participant
is refused.
"""

from __future__ import annotations

from collections.abc import Iterator

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.client.prims.physics import Articulation, RigidBody
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import Simulation, SimulationState, StatusCode, StatusError, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Body" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 0.2
    float physics:density = 1000
    double3 xformOp:translate = (0, 3, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
    }
    def Cube "arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        double3 xformOp:translate = (0.5, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "hinge" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/arm>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
        float drive:angular:physics:stiffness = 50
    }
}
"""

_TICK_NS = 1_000_000_000 // 60
# The mass of the 0.2 m cube at its authored density of 1000 kg/m^3.
_MASS = 8.0


@pytest.fixture
def paused() -> Iterator[tuple[LocalContext, Simulation]]:
    """Pause a PhysX run of the scene after its first step.

    Yields:
        The context over the scene's stage, and its paused simulation.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step(_TICK_NS)
            assert simulation.state == SimulationState.PAUSED
            yield context, simulation
            simulation.stop()
    finally:
        context.close()


def test_drive_types_are_set_before_physx_simulates_them() -> None:
    """Set drive types on the stage before the simulation starts, which PhysX then reports."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        robot = Articulation(context, "/Robot")
        robot.set_dof_drive_types("acceleration")
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step(_TICK_NS)
            assert robot.get_dof_drive_types() == [["acceleration"]]
            simulation.stop()
    finally:
        context.close()


@pytest.mark.parametrize("dof_indices", [None, [0]], ids=["whole", "indexed"])
def test_drive_types_refuse_a_write_while_physx_simulates_them(
    paused: tuple[LocalContext, Simulation], dof_indices: list[int] | None
) -> None:
    """Set drive types while PhysX serves the articulation, which refuses them as physics-owned and keeps them.

    Args:
        paused: The context, and its paused simulation.
        dof_indices: DOFs to set, or ``None`` for all.
    """
    context, _ = paused
    robot = Articulation(context, "/Robot")
    before = robot.get_dof_drive_types()
    with pytest.raises(StatusError) as refusal:
        robot.set_dof_drive_types("acceleration", dof_indices=dof_indices)
    assert refusal.value.code == StatusCode.INVALID_ARGUMENT
    assert dict(refusal.value.details).get("physics_owned")
    assert robot.get_dof_drive_types() == before


def test_a_density_written_while_paused_reaches_the_stage_but_not_the_mass(
    paused: tuple[LocalContext, Simulation],
) -> None:
    """Set a density while the simulation is paused, which the stage takes and the simulated mass does not follow.

    Args:
        paused: The context, and its paused simulation.
    """
    context, simulation = paused
    body = RigidBody(context, "/Body")
    np.testing.assert_allclose(body.get_masses().numpy(), [[_MASS]], rtol=1e-5)
    body.set_densities(np.array([[2000]], np.float32))
    simulation.step(_TICK_NS)
    np.testing.assert_array_equal(body.get_densities().numpy(), [[2000]])
    np.testing.assert_array_equal(context.read("/Body", "physics:density").numpy(), [[2000]])
    np.testing.assert_allclose(body.get_masses().numpy(), [[_MASS]], rtol=1e-5)


def test_a_density_written_while_the_simulation_runs_is_refused(paused: tuple[LocalContext, Simulation]) -> None:
    """Set a density from outside a participant while the simulation runs, which no engine serves, so it is refused.

    Args:
        paused: The context, and its paused simulation, which the test plays.
    """
    context, simulation = paused
    body = RigidBody(context, "/Body")
    simulation.play()
    try:
        assert simulation.state == SimulationState.RUNNING
        with pytest.raises(StatusError) as refusal:
            body.set_densities(np.array([[2000]], np.float32))
        assert refusal.value.code == StatusCode.PRECONDITION_FAILED
        assert dict(refusal.value.details).get("simulation_running")
    finally:
        simulation.pause()
    assert simulation.wait_until_paused(timeout_ns=10_000_000_000)
    simulation.step(_TICK_NS)
    np.testing.assert_array_equal(context.read("/Body", "physics:density").numpy(), [[1000]])
