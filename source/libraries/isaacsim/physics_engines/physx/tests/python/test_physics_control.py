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

"""Control native physics through an isaacsim.simulation simulation in one process."""

from __future__ import annotations

from contextlib import closing

import isaacsim.physics_engines.physx as physx
import pytest
import warp as wp
from isaacsim.common.interfaces import SimulationState
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, create_entity, make_physics
from isaacsim.simulation import StatusCode, StatusError, make_simulation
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
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


def test_first_step_initializes_and_advances_native_physics() -> None:
    """Advance physics at its own cadence and reuse the engine for a fresh session."""
    # The UsdContext only imports and owns the stage; all execution goes through the simulation, and a LocalContext
    # reads what it publishes.
    for _ in range(2):
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(_SCENE)
        try:
            with (
                make_simulation(stage.stage_id) as simulation,
                closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
            ):
                simulation.create()
                physics = make_physics()
                simulation.attach_participant("physics", physics, position=1)
                timing = simulation.inspect_timing()
                assert timing.state == SimulationState.PAUSED
                assert timing.current_time == 0
                assert timing.active_target is None
                assert timing.failure is None
                heights = []
                for target in (250_000_000, 500_000_000):
                    simulation.step_to(target)
                    timing = simulation.inspect_timing()
                    assert timing.current_time == target
                    assert timing.state == SimulationState.PAUSED
                    assert timing.active_target is None
                    assert timing.failure is None
                    now = simulation.current_time
                    pose = context.read("/Cube", "omni:fabric:worldMatrix", time=now).numpy().reshape(4, 4)
                    heights.append(float(pose[3, 2]))
                assert 2.0 > heights[0] > heights[1]
                assert heights[1] == pytest.approx(2.0 - 0.5 * 9.81 * 0.5**2, abs=0.06)

                # An invalid target must not integrate another step or change the confirmed clock.
                with pytest.raises(StatusError) as raised:
                    simulation.step_to(500_000_000)
                assert raised.value.code == StatusCode.INVALID_ARGUMENT
                assert simulation.inspect_timing().current_time == 500_000_000

                simulation.stop()
                assert simulation.inspect_timing().state == SimulationState.COMPLETED
                with pytest.raises(StatusError):
                    simulation.step_to(750_000_000)
                simulation.close()
                simulation.close()
        finally:
            stage.close()


def test_cpu_scene_can_sleep_and_wake_with_readback_suppressed() -> None:
    """Keep a falling body still while asleep and let gravity act again after waking it."""
    original_suppress_readback = physx.get_suppress_readback()
    original_device_ordinal = physx.get_tensor_device_ordinal()
    try:
        physx.set_suppress_readback(True)
        physx.set_tensor_device_ordinal(-1)
        with closing(make_usd_context(Backend.OVSTAGE)) as stage, wp.ScopedDevice("cpu"):
            stage.create_from_string(_SCENE)
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", make_physics(), position=1)
                simulation.step_to(100_000_000)
                body = create_entity("physx", "rigid-body", "/Cube")
                assert body is not None
                assert body.get_data("velocities").numpy().reshape(-1, 6)[0, 2] < -0.1

                body.put_to_sleep()
                simulation.step_to(300_000_000)
                assert body.get_data("velocities").numpy().reshape(-1, 6)[0, 2] == pytest.approx(0.0, abs=1e-5)

                body.wake_up()
                simulation.step_to(500_000_000)
                assert body.get_data("velocities").numpy().reshape(-1, 6)[0, 2] < -0.1
    finally:
        physx.set_tensor_device_ordinal(original_device_ordinal)
        physx.set_suppress_readback(original_suppress_readback)


@pytest.mark.parametrize("mixed", [False, True], ids=["direct-gpu", "mixed-scenes"])
def test_direct_gpu_attachment_rejects_sleep_for_empty_selection(mixed: bool) -> None:
    """Keep the DirectGPU sleep error and wake no-op with no valid indices selected."""
    if wp.get_cuda_device_count() == 0:
        pytest.skip("PhysX GPU dynamics needs a CUDA device")
    scene = _SCENE.replace("enableGPUDynamics = false", "enableGPUDynamics = true").replace('"MBP"', '"GPU"')
    if mixed:
        scene = scene.replace(
            "float physics:mass = 1", "float physics:mass = 1\n    rel physics:simulationOwner = </physicsScene>"
        )
        cpu_scene = (
            _SCENE.removeprefix(SIMULATION_STAGE_HEADER)
            .replace("physicsScene", "CpuScene")
            .replace('Cube "Cube"', 'Cube "CpuCube"')
            .replace("float physics:mass = 1", "float physics:mass = 1\n    rel physics:simulationOwner = </CpuScene>")
        )
        scene += cpu_scene
    original_suppress_readback = physx.get_suppress_readback()
    original_device_ordinal = physx.get_tensor_device_ordinal()
    try:
        physx.set_suppress_readback(True)
        physx.set_tensor_device_ordinal(0)
        with closing(make_usd_context(Backend.OVSTAGE)) as stage, wp.ScopedDevice("cpu"):
            stage.create_from_string(scene)
            with make_simulation(stage.stage_id) as simulation:
                simulation.create()
                config = PhysicsConfig()
                config.publish_transforms = False
                simulation.attach_participant("physics", make_physics(config), position=1)
                simulation.step_to(100_000_000)
                body = create_entity("physx", "rigid-body", "/Cube")
                assert body is not None

                invalid_indices = wp.array([-1], dtype=wp.int32)
                with pytest.raises(RuntimeError, match="DirectGPU disables sleeping"):
                    body.put_to_sleep(invalid_indices)
                with pytest.raises(RuntimeError, match="DirectGPU disables sleeping"):
                    body.put_to_sleep()
                body.wake_up(invalid_indices)
                body.wake_up()
                if mixed:
                    cpu_body = create_entity("physx", "rigid-body", "/CpuCube")
                    assert cpu_body is not None
                    with pytest.raises(RuntimeError, match="DirectGPU disables sleeping"):
                        cpu_body.put_to_sleep()
                    cpu_body.wake_up()
    finally:
        physx.set_tensor_device_ordinal(original_device_ordinal)
        physx.set_suppress_readback(original_suppress_readback)


_PARENTED_SCENE = _SCENE.replace(
    """def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}""",
    """def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Xform "Marker"
        {
            double3 xformOp:translate = (1, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}""",
)


def test_a_body_below_a_moved_parent_publishes_its_pose_below_a_reset_stack() -> None:
    """Publish poses through the body's local transform once its stack is reset, and derive its descendants."""
    import numpy as np
    import ovstage
    from isaacsim.usd.ovstage import borrow_stage

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_PARENTED_SCENE)
    try:
        with (
            make_simulation(stage.stage_id) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            for target in (250_000_000, 500_000_000):
                simulation.step_to(target)
            now = simulation.current_time
            body = context.read("/Parent/Cube", "omni:fabric:worldMatrix", time=now).numpy().reshape(4, 4)
            local = context.read("/Parent/Cube", "omni:xform", time=now).numpy().reshape(4, 4)
            marker = context.read("/Parent/Cube/Marker", "omni:fabric:worldMatrix", time=now).numpy().reshape(4, 4)
            # The parent's translation applies once, through the engine pose, and the marker follows the body.
            assert body[3, 0] == pytest.approx(5.0, abs=1.0e-4)
            assert body[3, 2] == pytest.approx(2.0 - 0.5 * 9.81 * 0.5**2, abs=0.06)
            np.testing.assert_allclose(local, body)
            np.testing.assert_allclose(marker[3, :3], body[3, :3] + [1, 0, 0], atol=1.0e-5)
            assert bool(context.read("/Parent/Cube", "omni:resetXformStack", time=now).numpy().item())

            # The reset is written with the first publication only, while poses follow every step.
            native = borrow_stage(stage.stage_pointer)
            ordinals = {}
            try:
                with ovstage.PathDictionary(native) as paths:
                    query = native.query_from_path_list(paths.create_path_list_from_strings(["/Parent/Cube"]))
                    for name in ("omni:resetXformStack", "omni:xform"):
                        with native.read_attributes(
                            query, [paths.intern_token(name)], ovstage.OrdinalRange.latest(ovstage.ORDINAL_MAX)
                        ) as read:
                            read.wait()
                            group = read.fetch_next()
                            ordinals[name] = group.columns[0].ordinal
                            native.release_group(group)
                    native.release_query(query).wait()
            finally:
                native.destroy()
            assert ordinals["omni:resetXformStack"] < ordinals["omni:xform"]
            simulation.stop()
    finally:
        stage.close()
