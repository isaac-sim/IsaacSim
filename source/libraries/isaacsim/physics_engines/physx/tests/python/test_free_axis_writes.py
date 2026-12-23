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

"""Write the DOF fields of an articulation that has a free axis while PhysX is paused.

PhysX reports a free axis's limits as the largest float in degrees, which a read gives in radians. A write of some DOFs
writes the values it read back for the others, so those values must reach PhysX as the free axis it reported: PhysX
refuses to limit a free axis while its articulation is in a scene.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.client.prims.physics import Articulation
from isaacsim.context.local import LocalContext, run_command_statistics
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import Simulation, SimulationState, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER


def _link(name: str, x: float) -> str:
    return f"""
    def Cube "{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = ({x}, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}"""


def _hinge(name: str, parent: str, child: str, limits: str) -> str:
    return f"""
    def PhysicsRevoluteJoint "{name}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {{
        rel physics:body0 = </Robot/{parent}>
        rel physics:body1 = </Robot/{child}>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0){limits}
        float drive:angular:physics:stiffness = 50
        float drive:angular:physics:damping = 5
    }}"""


# DOF 0 turns between -90 and 90 degrees; DOF 1 is free.
_SCENE = (
    SIMULATION_STAGE_HEADER
    + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{"""
    + _link("base", 0.0)
    + _link("link1", 0.5)
    + _link("link2", 1.0)
    + """
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }"""
    + _hinge(
        "limited",
        "base",
        "link1",
        """
        float physics:lowerLimit = -90
        float physics:upperLimit = 90""",
    )
    + _hinge("free", "link1", "link2", "")
    + """
}
"""
)


def _f32(values: object) -> np.ndarray:
    return np.array(values, np.float32)


def _apply(context: LocalContext, simulation: Simulation) -> None:
    """Take one step, before which physics applies the writes the context filed while paused, and none fails."""
    failed = run_command_statistics(context.stage_id)["failed"]
    simulation.step_to(simulation.current_time + 20_000_000)
    assert run_command_statistics(context.stage_id)["failed"] == failed


@pytest.fixture
def paused() -> Iterator[tuple[LocalContext, Simulation]]:
    """Pause a PhysX run of the scene after its first steps.

    Yields:
        The context over the scene's stage and its simulation, paused.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(50_000_000)
            assert simulation.state == SimulationState.PAUSED
            yield context, simulation
            simulation.stop()
    finally:
        context.close()


_LIMIT_WRITES: dict[str, tuple[Callable[[Articulation], object], list[float], list[float]]] = {
    "indexed": (lambda robot: robot.set_dof_limits(_f32([[-0.5]]), _f32([[0.5]]), dof_indices=[0]), [-0.5], [0.5]),
    "lower only": (lambda robot: robot.set_dof_limits(lower_limits=_f32([[-0.5]]), dof_indices=[0]), [-0.5], [1.5708]),
    "upper only": (lambda robot: robot.set_dof_limits(upper_limits=_f32([[0.5]]), dof_indices=[0]), [-1.5708], [0.5]),
    # Twice, so the second full write of the same selection takes the cached path.
    "values read back": (
        lambda robot: [robot.set_dof_limits(*robot.get_dof_limits()) for _ in range(2)],
        [-1.5708],
        [1.5708],
    ),
}


@pytest.mark.parametrize("write", list(_LIMIT_WRITES))
def test_a_limits_write_keeps_the_free_axis_free(paused: tuple[LocalContext, Simulation], write: str) -> None:
    """Write the limits of the limited DOF, or read them back, which keeps the free DOF's limits as PhysX reports them.

    Args:
        paused: The context and its simulation, paused.
        write: Which write of the limits to make.
    """
    context, simulation = paused
    robot = Articulation(context, "/Robot")
    free = context.read("/Robot", "articulation:dof-limits").numpy()[0, 1].copy()
    # PhysX reports the free axis as the largest float in degrees, which a read gives as a finite float in radians.
    assert np.isfinite(free).all() and (np.abs(free) > 1e36).all(), free
    call, lower, upper = _LIMIT_WRITES[write]
    call(robot)
    _apply(context, simulation)
    limits = context.read("/Robot", "articulation:dof-limits").numpy()[0]
    np.testing.assert_allclose(limits[0], [lower[0], upper[0]], rtol=1e-4)
    np.testing.assert_array_equal(limits[1], free)


@pytest.mark.parametrize(
    "attribute",
    [
        "articulation:dof-positions",
        "articulation:dof-velocities",
        "articulation:dof-position-targets",
        "articulation:dof-velocity-targets",
        "articulation:dof-stiffnesses",
        "articulation:dof-dampings",
        "articulation:dof-max-velocities",
        "articulation:dof-limits",
        "articulation:dof-friction-properties",
        "articulation:dof-drive-model-properties",
    ],
)
def test_writing_back_a_converted_field_keeps_its_values(
    paused: tuple[LocalContext, Simulation], attribute: str
) -> None:
    """Write back what a read gives of each DOF field whose units the engine converts, which changes none of it.

    Args:
        paused: The context and its simulation, paused.
        attribute: A DOF field that PhysX keeps in degrees and a read gives in radians, or the reverse.
    """
    context, simulation = paused
    before = context.read("/Robot", attribute).numpy().copy()
    context.write("/Robot", attribute, before)
    _apply(context, simulation)
    np.testing.assert_array_equal(context.read("/Robot", attribute).numpy(), before)


def test_limiting_a_free_axis_before_the_first_start_authors_the_stage() -> None:
    """Limit the free axis while the simulation is paused before its first start, which writes the stage instead."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            Articulation(context, "/Robot").set_dof_limits(_f32([[-0.5]]), _f32([[0.5]]), dof_indices=[1])
            np.testing.assert_allclose(context.read("/Robot", "articulation:dof-limits").numpy()[0, 1], [-0.5, 0.5])
            simulation.stop()
    finally:
        context.close()
