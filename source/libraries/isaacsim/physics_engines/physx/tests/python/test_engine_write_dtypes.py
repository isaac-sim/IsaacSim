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

"""Write PhysX engine data through a local context with numbers of another dtype than the setter's."""

from __future__ import annotations

from collections.abc import Iterator
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    double3 xformOp:translate = (0, -5, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "base" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
    }
    def Cube "arm" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        double3 xformOp:translate = (0, 0, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "rootJoint"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "hinge" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/arm>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, 0, -0.5)
    }
}
"""


class _Paused:
    """A context over a paused PhysX run, whose engine writes physics applies at its next step (apply())."""

    def __init__(self, context: LocalContext, simulation: Any) -> None:
        self.context = context
        self._simulation = simulation

    def apply(self) -> None:
        """Step the run past physics' next step, so physics applies the writes filed while paused."""
        self._simulation.step(20_000_000)


@pytest.fixture
def paused() -> Iterator[_Paused]:
    """Pause a PhysX run of the scene after its first steps; engine writes are filed for physics' next step.

    Yields:
        The context over the scene's stage, its simulation paused.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(50_000_000)
            yield _Paused(context, simulation)
            simulation.stop()
    finally:
        context.close()


@pytest.mark.parametrize(
    ("paths", "attribute", "values"),
    [
        pytest.param(
            ["/Robot"],
            "articulation:dof-position-targets",
            np.array([[0.5]], np.float64),
            id="float64",
        ),
        pytest.param(
            ["/Robot"],
            "articulation:dof-stiffnesses",
            np.array([[100]], np.int64),
            id="int64",
        ),
        pytest.param(
            ["/Robot"],
            "articulation:dof-dampings",
            np.array([[3]], np.int32),
            id="int32",
        ),
        pytest.param(
            ["/Robot"],
            "articulation:inertias",
            np.tile(np.eye(3).reshape(1, 1, 9) * 0.25, (1, 2, 1)),
            id="float64-inertias",
        ),
        pytest.param(
            ["/Cube"],
            "rigid-body:transforms",
            np.array([[1, 2, 3, 0, 0, 0, 1]], np.float64),
            id="pose",
        ),
        pytest.param(
            ["/Cube"],
            "rigid-body:masses",
            np.array([[2.5]], np.float64),
            id="rigid-mass-batch-path",
        ),
    ],
)
def test_a_floating_setter_takes_numbers_of_another_dtype_as_its_own(
    paused: _Paused, paths: list[str], attribute: str, values: np.ndarray
) -> None:
    """Write whole engine fields while paused with numbers of another dtype, which the engine reads as float32.

    Physics applies the writes at its next step; a pose then moves by that step's integration only.

    Args:
        paused: The context, its simulation paused.
        paths: Prims to write.
        attribute: Engine field.
        values: Numbers of another dtype than the setter's float32.
    """
    paused.context.write(paths, attribute, values)
    paused.apply()
    stored = paused.context.read(paths, attribute).numpy()
    assert stored.dtype == np.float32
    tolerance = 0.05 if attribute == "rigid-body:transforms" else 1e-6
    np.testing.assert_allclose(
        stored,
        values.astype(np.float32).reshape(stored.shape),
        rtol=1e-6,
        atol=tolerance,
    )


def test_wake_up_takes_its_int32_indices_as_given(paused: _Paused) -> None:
    """Wake a body through its index setter, which declares int32 indices, not a floating-point tensor.

    Args:
        paused: The context, its simulation paused.
    """
    paused.context.write(["/Cube"], "rigid-body:wake-up", np.array([0], np.int32))
    paused.apply()


def test_a_boolean_setter_keeps_the_numbers_it_is_given(paused: _Paused) -> None:
    """Write gravity flags as fractions, which the engine takes as set when nonzero, as it did before any cast.

    Args:
        paused: The context, its simulation paused.
    """
    context = paused.context
    links = context.read(["/Robot"], "articulation:disable-gravities").numpy()
    context.write(
        ["/Robot"],
        "articulation:disable-gravities",
        np.full(links.shape, 0.5, np.float32),
    )
    paused.apply()
    assert context.read(["/Robot"], "articulation:disable-gravities").numpy().all()
    context.write(["/Robot"], "articulation:disable-gravities", np.zeros(links.shape, np.float32))
    paused.apply()
    assert not context.read(["/Robot"], "articulation:disable-gravities").numpy().any()
