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

"""Host code's reads of Newton data while a simulation is paused keep their values after the engine moves on.

Newton's getters return storage that its views reuse: the next getter call or step overwrites it. A local context's
read copies it, on the engine's device, so a result the caller keeps is its own.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import closing

import isaacsim.physics.registration as registration
import numpy as np
import pytest
import warp as wp
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import NewtonConfig
from isaacsim.simulation import RationalRate, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene"
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 1
        float3 physics:diagonalInertia = (0.01, 0.01, 0.01)
    }
    def Xform "link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 1
        float3 physics:diagonalInertia = (0.01, 0.01, 0.01)
        double3 xformOp:translate = (0.5, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "joint"
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/link>
        uniform token physics:axis = "Y"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
    }
}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
    double size = 0.1
    double3 xformOp:translate = (0, 3, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""
_RATE = RationalRate(60)
_TICK_NS = 1_000_000_000 // 60
_TIMEOUT_NS = 420_000_000_000

# Entity rows and entity matrices, of an articulation and of a rigid body. The writes and the step below change each of
# them. The contact getters, whose values stay zero for a falling body, are checked by the storage each read returns.
_READS = (
    ("/Robot", "articulation:dof-positions"),
    ("/Robot", "articulation:dof-velocities"),
    ("/Robot", "articulation:link-transforms"),
    ("/Robot", "articulation:link-velocities"),
    ("/Body", "rigid-body:transforms"),
    ("/Body", "rigid-body:velocities"),
)

_DEVICES = [
    "cpu",
    pytest.param(
        "cuda:0",
        marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA device required"),
    ),
]


@pytest.fixture(autouse=True)
def _restore_active_engines() -> Iterator[None]:
    """Reactivate the engines that were active before each test, as selecting Newton deactivates the others.

    Yields:
        Control while the test runs.
    """
    active = {
        registration.get_simulation_name(simulation_id)
        for simulation_id in registration.get_simulation_ids()
        if registration.is_simulation_active(simulation_id)
    }
    yield
    for simulation_id in registration.get_simulation_ids():
        if registration.get_simulation_name(simulation_id) in active:
            registration.activate_simulation(simulation_id)


@pytest.mark.parametrize("device", _DEVICES)
def test_a_paused_read_keeps_its_values_and_device_after_the_state_changes(
    device: str,
) -> None:
    """Each kept result holds what was read, on Newton's device, after writes, a step and the getters' next calls.

    Args:
        device: Newton's simulation device.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.rate = _RATE
    config.engine_config = NewtonConfig(device=device)
    config.hierarchy_computation_model = "cpu"
    try:
        with closing(make_physics(config)) as physics:
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=_TIMEOUT_NS,
                activation_timeout_ns=_TIMEOUT_NS,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step(_TICK_NS)
                kept = [context.read(path, attribute) for path, attribute in _READS]
                for (_, attribute), result in zip(_READS, kept, strict=True):
                    assert result.device == wp.get_device(device), attribute
                taken = [result.numpy().copy() for result in kept]

                # Writes, which physics applies before its next step, a second read of every getter, and that step,
                # before the caller looks at its results again.
                # Newton takes writes on its own device.
                def on_device(values: np.ndarray) -> wp.array:
                    return wp.array(values, dtype=wp.float32, device=device)

                context.write("/Robot", "articulation:dof-positions", on_device(taken[0] + 0.5))
                context.write("/Robot", "articulation:dof-velocities", on_device(taken[1] + 1.0))
                context.write(
                    "/Body",
                    "rigid-body:velocities",
                    on_device(np.array([[1, 0, 0, 0, 0, 0]], np.float32)),
                )
                for path, attribute in _READS:
                    context.read(path, attribute)
                simulation.step(_TICK_NS)
                later = [context.read(path, attribute).numpy() for path, attribute in _READS]
                unchanged = [
                    attribute
                    for (_, attribute), values, after in zip(_READS, taken, later, strict=True)
                    if np.array_equal(after, values)
                ]
                assert not unchanged, f"the engine state did not change: {unchanged}"
                changed = [
                    attribute
                    for (_, attribute), result, values in zip(_READS, kept, taken, strict=True)
                    if not np.array_equal(result.numpy(), values)
                ]
                assert not changed, f"kept results changed with the engine: {changed}"
                # Newton's contact getters return the same buffers at every call; each read has arrays of its own.
                first, second = (context.read("/Body", "net-contact-forces") for _ in range(2))
                assert first.device == wp.get_device(device)
                assert first.ptr != second.ptr
                first, second = (context.read("/Body", "raw-contact-data") for _ in range(2))
                assert all(item.device == wp.get_device(device) for item in first)
                assert not {item.ptr for item in first} & {item.ptr for item in second}
                simulation.stop()
    finally:
        context.close()
