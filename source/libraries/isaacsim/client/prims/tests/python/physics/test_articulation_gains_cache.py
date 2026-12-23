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

"""The default gains that ``switch_dof_control_mode`` restores, recorded as commanded while PhysX runs."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import closing
from dataclasses import dataclass
from typing import Any

import numpy as np
import pytest
from isaacsim.client.prims.physics import Articulation
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsManager, make_physics
from isaacsim.physics_engines import physx
from isaacsim.simulation import make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

# Two fixed-base arms of two driven revolute joints each, authored with stiffness 50 and damping 5.
_ARMS = (
    SIMULATION_STAGE_HEADER
    + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""
    + "".join(
        f"""def Xform "Robot{index}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{{
    double3 xformOp:translate = ({5 * index}, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
"""
        + "".join(f"""
    def Cube "{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = ({x}, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}""" for name, x in (("base", 0.0), ("link1", 0.5), ("link2", 1.0)))
        + f"""
    def PhysicsFixedJoint "root"
    {{
        rel physics:body1 = </Robot{index}/base>
    }}"""
        + "".join(f"""
    def PhysicsRevoluteJoint "{name}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {{
        rel physics:body0 = </Robot{index}/{parent}>
        rel physics:body1 = </Robot{index}/{child}>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
        float drive:angular:physics:stiffness = 50
        float drive:angular:physics:damping = 5
    }}""" for name, parent, child in (("joint1", "base", "link1"), ("joint2", "link1", "link2")))
        + """
}
"""
        for index in range(2)
    )
)

_PATHS = ["/Robot0", "/Robot1"]
_STEP_NS = 1_000_000_000 // 60 + 1


@dataclass
class _Run:
    """A paused PhysX run: engine writes are filed, and physics applies them at its next step."""

    context: Any
    simulation: Any

    def step(self) -> None:
        """Let physics apply what was filed."""
        self.simulation.step(_STEP_NS)

    def restored(self, robot: Articulation) -> tuple[np.ndarray, np.ndarray]:
        """Switch to velocity control and back to position control, and read the gains physics applied.

        Args:
            robot: The articulation whose control mode is switched.

        Returns:
            The stiffnesses and the dampings that position control restored.
        """
        robot.switch_dof_control_mode("velocity")
        self.step()
        robot.switch_dof_control_mode("position")
        self.step()
        stiffnesses, dampings = robot.get_dof_gains()
        return stiffnesses.numpy(), dampings.numpy()


@pytest.fixture
def run() -> Iterator[_Run]:
    """A paused PhysX run of the two arms.

    Yields:
        The run.
    """
    assert physx.activate()
    # Reads use the engine selected for the process, which an earlier test may have changed.
    assert PhysicsManager.get_instance().switch_physics_engine("physx")
    physx.set_suppress_readback(False)
    with closing(make_local_context()) as context:
        context.create_from_string(_ARMS)
        context.finalize()
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            try:
                yield _Run(context, simulation)
            finally:
                simulation.stop()


def test_two_disjoint_calls_before_one_step_are_both_restored(run: _Run) -> None:
    """Two calls that write different arms before physics applies either are both recorded, as commanded."""
    robot = Articulation(run.context, _PATHS)
    robot.set_dof_gains(np.array([[10.0, 11.0]], np.float32), np.array([[1.0, 1.5]], np.float32), indices=[0])
    robot.set_dof_gains(np.array([[20.0, 21.0]], np.float32), np.array([[2.0, 2.5]], np.float32), indices=[1])
    run.step()
    stiffnesses, dampings = run.restored(robot)
    np.testing.assert_allclose(stiffnesses, [[10.0, 11.0], [20.0, 21.0]])
    np.testing.assert_allclose(dampings, [[1.0, 1.5], [2.0, 2.5]])


def test_elements_a_call_does_not_write_keep_their_record_over_another_writer(run: _Run) -> None:
    """Another object's damping write is not picked up by a later call of this object that writes only stiffness."""
    robot = Articulation(run.context, _PATHS)
    robot.set_dof_gains(np.full((2, 2), 10.0, np.float32), np.full((2, 2), 1.0, np.float32))
    run.step()
    Articulation(run.context, _PATHS).set_dof_gains(dampings=np.full((2, 2), 7.0, np.float32))
    run.step()
    robot.set_dof_gains(stiffnesses=np.full((2, 2), 20.0, np.float32))
    run.step()
    stiffnesses, dampings = run.restored(robot)
    np.testing.assert_allclose(stiffnesses, np.full((2, 2), 20.0))
    np.testing.assert_allclose(dampings, np.full((2, 2), 1.0))


def test_an_accepted_stiffness_is_recorded_when_the_damping_of_the_call_is_refused(run: _Run) -> None:
    """With recorded gains, a call whose damping is refused throws, and keeps the stiffness it wrote recorded."""
    robot = Articulation(run.context, _PATHS)
    robot.set_dof_gains(np.full((2, 2), 10.0, np.float32), np.full((2, 2), 1.0, np.float32))
    run.step()
    with pytest.raises((StatusError, ValueError)):
        robot.set_dof_gains(np.full((2, 2), 30.0, np.float32), np.ones((3, 3), np.float32))
    run.step()
    stiffnesses, dampings = run.restored(robot)
    np.testing.assert_allclose(stiffnesses, np.full((2, 2), 30.0))
    np.testing.assert_allclose(dampings, np.full((2, 2), 1.0))


def test_a_broadcast_value_and_a_negative_dof_index_are_recorded_as_the_write_resolves_them(run: _Run) -> None:
    """A (1, 1) integer stiffness for the last DOF (index -1) is recorded for every arm, cast to the recorded dtype.

    The first call fills the record by reading every gain, before its write.
    """
    robot = Articulation(run.context, _PATHS)
    authored_stiffnesses, authored_dampings = (gains.numpy() for gains in robot.get_dof_gains())
    robot.set_dof_gains(stiffnesses=np.array([[30]], np.int32), dof_indices=[-1])
    run.step()
    stiffnesses, dampings = run.restored(robot)
    np.testing.assert_allclose(stiffnesses, [[authored_stiffnesses[0, 0], 30.0], [authored_stiffnesses[1, 0], 30.0]])
    np.testing.assert_allclose(dampings, authored_dampings)
