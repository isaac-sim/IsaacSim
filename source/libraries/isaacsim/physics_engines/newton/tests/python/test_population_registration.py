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

"""Register the Newton population description with each Newton simulation."""

from __future__ import annotations

from collections.abc import Iterator

import pytest
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics_engines.newton import register, unregister
from isaacsim.usd.ovstage import apply_population, get_applied_populations
from isaacsim_test import SIMULATION_STAGE_HEADER

_NAME = "newton_population_test"

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {}
"""


def test_a_simulation_registers_its_population_until_unregistered() -> None:
    """Apply the population registered under the simulation name, and refuse it once the simulation is gone."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(_SCENE)
    try:
        # Registered after import, so the stage needs it applied.
        simulation_id = register(simulation_name=_NAME)
        try:
            assert apply_population(context.stage_id, _NAME.upper())
            assert get_applied_populations(context.stage_id)[-1] == _NAME
        finally:
            unregister(simulation_id)
        with pytest.raises(ValueError):
            apply_population(context.stage_id, "other_" + _NAME)
        # The stage keeps the data the removed registration populated, and its name stays applied.
        assert not apply_population(context.stage_id, _NAME)
    finally:
        context.close()

    later = make_usd_context(Backend.OVSTAGE)
    later.create_from_string(_SCENE)
    try:
        with pytest.raises(ValueError):
            apply_population(later.stage_id, _NAME)
    finally:
        later.close()


def test_simulations_sharing_a_name_share_its_population() -> None:
    """Keep the population of a name until the last simulation registered under it is unregistered."""
    first = register(simulation_name=_NAME)
    try:
        # The registration is case-insensitive, like the engine selection of a physics participant.
        second = register(simulation_name=_NAME.upper())
    except BaseException:
        unregister(first)
        raise
    unregister(first)
    try:
        context = make_usd_context(Backend.OVSTAGE)
        context.create_from_string(_SCENE)
        try:
            assert _NAME in get_applied_populations(context.stage_id)
        finally:
            context.close()
    finally:
        unregister(second)
    later = make_usd_context(Backend.OVSTAGE)
    later.create_from_string(_SCENE)
    try:
        assert _NAME not in get_applied_populations(later.stage_id)
        with pytest.raises(ValueError):
            apply_population(later.stage_id, _NAME)
    finally:
        later.close()


_FALL_SCENE = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def PhysicsScene "PhysicsScene" {}
    def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
    {
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""
# Unauthored gravity is 9.81 m/s^2 only when the engine's population derived it.
_FALLEN_HEIGHT = 2.0 - 0.5 * 9.81


@pytest.fixture
def physx_backend() -> None:
    """Register OvPhysX for the mixed-engine cases."""
    from _physics_setup import load_physx_backend

    load_physx_backend()


@pytest.fixture
def newton_engine() -> Iterator[str]:
    """Register a CPU Newton simulation for the duration of a test.

    Yields:
        The name the simulation is registered under.

    """
    from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig

    config = NewtonConfig(device="cpu", use_cuda_graph=False, solver=MuJoCoSolverConfig(use_mujoco_cpu=True))
    simulation_id = register(config, simulation_name="newton_fall_test")
    try:
        yield "newton_fall_test"
    finally:
        unregister(simulation_id)


def _imported(scene: str):
    from isaacsim.context.local import make_local_context

    context = make_local_context()
    context.create_from_string(scene)
    context.finalize()
    return context


@pytest.mark.usefixtures("physx_backend")
@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_both_engines_fall_through_the_physics_manager_on_one_import(engine: str, newton_engine: str) -> None:
    """Simulate unauthored gravity with either engine attached directly to a stage imported with both registered."""
    from isaacsim.physics.manager import PhysicsManager

    name = newton_engine if engine == "newton" else "physx"
    manager = PhysicsManager.get_instance()
    context = _imported(_FALL_SCENE)
    try:
        assert {"physx", newton_engine} <= set(get_applied_populations(context.stage_id))
        assert manager.switch_physics_engine(name)
        manager.setup(delta_time=1.0 / 60.0)
        assert manager.initialize(context.stage_pointer, context.stage_id)
        try:
            manager.step(steps=60)
            height = context.read(["/World/Cube"], "transforms").numpy()[0][2]
        finally:
            manager.invalidate()
            manager.switch_physics_engine("physx")
        assert height == pytest.approx(_FALLEN_HEIGHT, abs=0.15)
    finally:
        context.close()


@pytest.mark.usefixtures("physx_backend")
@pytest.mark.parametrize("engine", ["physx", "newton"])
def test_both_engines_fall_as_participants_on_one_import(engine: str, newton_engine: str) -> None:
    """Simulate unauthored gravity with either engine run by a simulation on a stage imported with both registered."""
    from contextlib import closing

    from isaacsim.context.local import make_local_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from isaacsim.simulation import make_simulation

    config = PhysicsConfig()
    config.engine = newton_engine if engine == "newton" else "physx"
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(_FALL_SCENE)
    try:
        with (
            closing(make_local_context(context.stage_id, Backend.OVSTAGE)) as reader,
            make_simulation(context.stage_id) as simulation,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(config), position=1)
            simulation.step_to(1_000_000_000)
            published = reader.read("/World/Cube", "omni:fabric:worldMatrix", time=simulation.current_time)
            pose = published.numpy().reshape(4, 4)
            simulation.close()
        assert float(pose[3, 2]) == pytest.approx(_FALLEN_HEIGHT, abs=0.15)
    finally:
        context.close()


def test_the_physics_manager_refuses_an_engine_registered_after_the_import() -> None:
    """Fail the direct attach of an engine whose data the imported stage lacks, instead of simulating without it."""
    from isaacsim.physics.manager import PhysicsManager
    from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig

    context = _imported(_FALL_SCENE)
    try:
        config = NewtonConfig(device="cpu", use_cuda_graph=False, solver=MuJoCoSolverConfig(use_mujoco_cpu=True))
        simulation_id = register(config, simulation_name="newton_late_test")
        manager = PhysicsManager.get_instance()
        try:
            assert "newton_late_test" not in get_applied_populations(context.stage_id)
            assert manager.switch_physics_engine("newton_late_test")
            manager.setup(delta_time=1.0 / 60.0)
            assert not manager.initialize(context.stage_pointer, context.stage_id)
        finally:
            manager.switch_physics_engine("physx")
            unregister(simulation_id)
    finally:
        context.close()


_JOINT_SCENE = SIMULATION_STAGE_HEADER + """def Xform "World"
{{
    def PhysicsScene "PhysicsScene" {{}}
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {{
        def Cube "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {{}}
        def Cube "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
        {{
            double3 xformOp:translate = (0, 0, 2)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
        def PhysicsFixedJoint "Anchor"
        {{
            rel physics:body1 = </World/Robot/Base>
        }}
        def PhysicsRevoluteJoint "Hinge" (prepend apiSchemas = ["NewtonJointAPI", "MjcJointAPI"])
        {{
            uniform token physics:axis = "X"
            rel physics:body0 = </World/Robot/Base>
            rel physics:body1 = </World/Robot/Link>
            point3f physics:localPos0 = (0, 0, 1)
            point3f physics:localPos1 = (0, 0, -1)
            custom float mjc:damping = 0.5
            {newton_damping}
        }}
    }}
}}
"""


@pytest.mark.parametrize(
    ("newton_damping", "expected_damping"),
    [("", 0.5), ("float newton:damping = 0", 0.0), ("float newton:damping = 0.01745329252", 1.0)],
    ids=["mujoco-only", "newton-zero", "newton-override"],
)
def test_newton_preserves_authored_joint_damping(
    newton_damping: str, expected_damping: float, newton_engine: str
) -> None:
    """Use MuJoCo damping only when Newton damping is unauthored, preserving explicit zero and override values.

    OVNewton's population preserves authored Newton joint overrides. Angular Newton damping is authored per degree
    and converted to per radian; MuJoCo damping is already per radian.
    """
    from isaacsim.physics.manager import PhysicsManager
    from isaacsim.physics.registration import get_simulation_ids, get_simulation_name
    from isaacsim.physics_engines.newton import get_registry

    manager = PhysicsManager.get_instance()
    context = _imported(_JOINT_SCENE.format(newton_damping=newton_damping))
    try:
        assert manager.switch_physics_engine(newton_engine)
        try:
            manager.setup(delta_time=1.0 / 60.0)
            assert manager.initialize(context.stage_pointer, context.stage_id)
            simulation_id = next(
                identifier for identifier in get_simulation_ids() if get_simulation_name(identifier) == newton_engine
            )
            registry = get_registry(simulation_id)
            assert registry is not None
            assert registry.stage.model is not None
            assert registry.stage.model.joint_damping.numpy() == pytest.approx([expected_damping])
        finally:
            manager.invalidate()
            manager.switch_physics_engine("physx")
    finally:
        context.close()


def test_a_failed_population_registration_unregisters_the_simulation(monkeypatch: pytest.MonkeyPatch) -> None:
    """Roll back the simulation registration when its population cannot be registered."""
    import isaacsim.physics.registration as physics_registration
    import isaacsim.usd.ovstage

    before = {int(simulation_id.id) for simulation_id in physics_registration.get_simulation_ids()}

    def refuse(name: str, descs: object) -> None:
        raise ValueError("refused")

    monkeypatch.setattr(isaacsim.usd.ovstage, "register_population", refuse)
    with pytest.raises(ValueError, match="refused"):
        register(simulation_name="newton_refused_test")
    after = {int(simulation_id.id) for simulation_id in physics_registration.get_simulation_ids()}
    assert after == before


def test_a_simulation_registers_without_a_population_when_ovnewton_is_unavailable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Register the simulation but no population when the OVStage runtime or ovnewton cannot load."""
    import isaacsim.physics_engines.runtime as runtime
    from isaacsim.physics_engines.newton import get_registry

    def unavailable() -> None:
        raise ImportError("ovnewton is not installed")

    monkeypatch.setattr(runtime, "setup", unavailable)
    simulation_id = register(simulation_name="newton_unavailable_test")
    try:
        assert not get_registry(simulation_id).owns_population
        context = make_usd_context(Backend.OVSTAGE)
        context.create_from_string(_SCENE)
        try:
            assert "newton_unavailable_test" not in get_applied_populations(context.stage_id)
            with pytest.raises(ValueError):
                apply_population(context.stage_id, "newton_unavailable_test")
        finally:
            context.close()
    finally:
        unregister(simulation_id)
