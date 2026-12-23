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

"""Classify a local context's data by Newton's schema rules while a simulation runs with a Newton participant."""

from __future__ import annotations

import threading
import time
from collections.abc import Iterator
from contextlib import closing

import isaacsim.physics.registration as registration
import numpy as np
import pytest
import warp as wp
from isaacsim.context.local import LocalContext, run_command_statistics
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import NewtonConfig
from isaacsim.simulation import RationalRate, SimulationState, SimulationViewContext, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Cube "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
)
{
    double size = 1
    double velocities = 2
    double3 xformOp:translate = (0, 0, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Points "Points"
{
    point3f[] points = [(0, 0, 0), (1, 0, 0)]
    vector3f[] velocities = [(1, 2, 3), (4, 5, 6)]
}
"""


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


def _wait_for(condition, timeout: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.001)
    return condition()


def test_newton_schema_rules_make_a_rigid_body_velocities_engine_data_during_a_run() -> None:
    """Read a rigid body's held `velocities` from Newton during a run, by Newton's rule, and points' from the stage."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    try:
        with closing(make_physics(config)) as physics:
            # Data calls use the one engine selected for the process, which the configured execution registered, as an
            # application that runs Newton selects it. Another loaded engine, such as PhysX, would otherwise leave no
            # engine selected, and the context would refuse engine data during the run.
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                simulation.play()
                try:
                    assert simulation.state == SimulationState.RUNNING
                    # The cube holds a stage attribute of that name, a scalar, but Newton's rule makes it a rigid body,
                    # whose catalog lists `velocities`, so it is engine data, which the context reads from the running
                    # engine: the body's linear and angular velocity, never the stage's value. The body falls along -z.
                    body_velocities = context.read("/Body", "velocities").numpy()
                    assert body_velocities.shape == (1, 6)
                    assert body_velocities[0, 2] < 0
                    np.testing.assert_allclose(context.read("/Points", "velocities").numpy(), [[[1, 2, 3], [4, 5, 6]]])
                finally:
                    simulation.pause()
                assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
                simulation.stop()
    finally:
        context.close()


def test_a_configured_newton_participant_takes_engine_writes_during_a_run_at_its_next_step() -> None:
    """Write and read a body's velocity from outside a participant during a run, which Newton, configured, serves.

    The participant names no registered engine, as an engine configuration makes it; its configured execution reports
    the simulation it registered, so the context files the write for it, and Newton applies it before its next step.
    Reads come from the engine under the call's lease. Every test here closes its participants.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    velocity = np.array([[1.5, -2.0, 0.0]], np.float32)
    try:
        with closing(make_physics(config)) as physics:
            # Data calls use the one engine selected for the process, which the configured execution registered, as an
            # application that runs Newton selects it.
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                simulation.play()
                try:
                    assert simulation.state == SimulationState.RUNNING
                    context.write("/Body", "physics:velocity", velocity)
                    # Reads of engine data come from the engine, as a copy of its state.
                    assert context.read("/Body", "physics:velocity").numpy().shape == (
                        1,
                        3,
                    )
                    # Newton applies the filed write before its next step; pause only after that step, or the write
                    # stays pending through the pause.
                    assert _wait_for(
                        lambda: run_command_statistics(context.stage_id)["applied"] == 1, timeout=60.0
                    ), run_command_statistics(context.stage_id)
                finally:
                    simulation.pause()
                assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
                # Gravity acts along z only, so the horizontal velocity stays as written.
                np.testing.assert_allclose(
                    context.read("/Body", "physics:velocity").numpy()[0, :2],
                    velocity[0, :2],
                    rtol=1e-4,
                )
                simulation.stop()
    finally:
        context.close()


_TWO_BODIES = _SCENE + """def Cube "Other" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
)
{
    double size = 1
    double3 xformOp:translate = (5, 0, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


@pytest.mark.parametrize("form", ["configured", "registered"])
def test_writes_filed_for_newton_are_applied_by_newton_while_another_engine_is_selected(
    form: str,
) -> None:
    """Engine writes are prepared and applied for the Newton simulation physics bound at attach, whatever is selected.

    A write filed before another engine is selected, and a single write and a batch after it, for bodies no earlier
    call cached, reach Newton while the other engine stays selected through physics' drain, configured or registered.

    Args:
        form: Newton as a configured execution, or registered under its default name.
    """
    from isaacsim.context.local import run_command_statistics
    from isaacsim.physics_engines.newton import register, unregister

    context = LocalContext()
    context.create_from_string(_TWO_BODIES)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.hierarchy_computation_model = "cpu"
    registered = None
    if form == "configured":
        config.engine_config = NewtonConfig(device="cpu")
    else:
        registered = register(NewtonConfig(device="cpu", use_cuda_graph=False))
    other = registration.register_simulation(registration.SimulationBackend(), "newton-pinning-other")
    manager = PhysicsManager.get_instance()

    def statistics() -> dict[str, int]:
        return run_command_statistics(context.stage_id)

    first = np.array([[1.5, -2.0, 0.0]], np.float32)
    second = np.array([[-1.0, 0.5, 0.0]], np.float32)
    try:
        with closing(make_physics(config)) as physics:
            assert manager.switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                simulation.play()
                try:
                    assert simulation.state == SimulationState.RUNNING
                    context.write("/Body", "physics:velocity", first)
                    assert manager.switch_physics_engine("newton-pinning-other")
                    context.write("/Other", "physics:velocity", first)
                    context.write_batch(
                        [
                            (["/Body"], "physics:velocity", second),
                            (["/Other"], "physics:velocity", second),
                        ]
                    )
                    assert _wait_for(
                        lambda: statistics()["applied"] >= 3 and statistics()["pending"] == 0,
                        120.0,
                    ), statistics()
                finally:
                    assert manager.switch_physics_engine("newton")
                    simulation.pause()
                assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
                assert statistics()["failed"] == 0, statistics()
                np.testing.assert_allclose(
                    context.read(["/Body", "/Other"], "physics:velocity").numpy()[:, :2],
                    np.repeat(second[:, :2], 2, axis=0),
                    rtol=1e-4,
                )
                simulation.stop()
    finally:
        registration.unregister_simulation(other)
        if registered is not None:
            unregister(registered)
        context.close()


_FORCE_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Cube "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
)
{
    double size = 1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_a_later_force_filed_for_newton_replaces_the_pending_one_and_other_forces_add_up(device: str) -> None:
    """File forces and a wrench while paused: a later same-key force replaces the pending one, and the rest act.

    A later `apply-forces` write to the body replaces the pending one, also across a velocity write, on either
    device. Newton's force kernels add to the body's force, so forces of other keys (a wrench) add up as PhysX CPU adds
    them. The wrench's torque is taken where the body is when it is applied, before a later pose write moves it.

    Args:
        device: Newton's device, which also holds the written forces.
    """
    from isaacsim.context.local import run_command_statistics

    if device != "cpu" and wp.get_cuda_device_count() == 0:
        pytest.skip("Newton on CUDA needs a CUDA device")
    context = LocalContext()
    context.create_from_string(_FORCE_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device=device)
    config.hierarchy_computation_model = "cpu"

    def write(name: str, values: list[float]) -> None:
        context.write("/Body", name, wp.array(np.array([values], np.float32), device=device))

    try:
        with closing(make_physics(config)) as physics:
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                center = context.read("/Body", "rigid-body:transforms").numpy()[0, :3].tolist()
                before = context.read("/Body", "rigid-body:velocities").numpy()[0]
                write("apply-forces", [10.0, 0.0, 0.0])
                write("apply-forces", [20.0, 0.0, 0.0])
                # 1 above the centre of mass: the torque about it is (0, 7, 0); about the moved centre, (0, -14, 0).
                write("apply-forces-and-torques-at-position", [7.0, 0, 0, 0, 0, 0, center[0], center[1], center[2] + 1])
                write("physics:velocity", [0.0, 1.0, float(before[2])])
                write("apply-forces", [3.0, 0.0, 0.0])
                write("rigid-body:transforms", [center[0], center[1], center[2] + 3.0, 0.0, 0.0, 0.0, 1.0])
                statistics = run_command_statistics(context.stage_id)
                # The force of 20 replaces the force of 10, and the force of 3, filed after the velocity, replaces it.
                assert (statistics["filed"], statistics["coalesced"]) == (6, 2), statistics
                simulation.step(1_000_000_000 // 60 + 1)
                statistics = run_command_statistics(context.stage_id)
                assert (statistics["applied"], statistics["failed"], statistics["pending"]) == (4, 0, 0)
                velocities = context.read("/Body", "rigid-body:velocities").numpy()[0]
                # The body of mass 1 integrates 7 + 3 along x for one 1/60 s step from the written velocity.
                np.testing.assert_allclose(velocities[:2], [10.0 / 60.0, 1.0], atol=1e-4)
                assert velocities[4] > 0.0, velocities
                simulation.stop()
    finally:
        context.close()


def _newton_run_with_a_force_at_time_zero(context: LocalContext, force: float, steps: int) -> float:
    """Run Newton once: a controller before physics writes a force in its time-zero activation, then the run steps.

    Args:
        context: The context over the body's stage.
        force: The force along x the controller writes.
        steps: The physics steps the run takes after time zero.

    Returns:
        The body's velocity along x at the end.
    """
    from isaacsim.context.local import run_command_statistics

    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    with closing(make_physics(config)) as physics:
        assert PhysicsManager.get_instance().switch_physics_engine("newton")
        with make_simulation(
            context.stage_id,
            startup_timeout_ns=420_000_000_000,
            activation_timeout_ns=420_000_000_000,
        ) as simulation:
            simulation.create()
            simulation.attach_participant("controller", position=1)
            simulation.attach_participant("physics", physics, position=2)
            controller = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60)))

            def control() -> None:
                first = True
                while controller.step():
                    if first and force:
                        context.write("/Body", "apply-forces", np.array([[force, 0.0, 0.0]], np.float32))
                    first = False

            controlling = threading.Thread(target=control)
            controlling.start()
            try:
                # 1 ns reaches time zero, which Newton does not integrate.
                simulation.step(1)
                statistics = run_command_statistics(context.stage_id)
                assert (statistics["applied"], statistics["pending"]) == (1 if force else 0, 0), statistics
                for _ in range(steps):
                    simulation.step(1_000_000_000 // 60 + 1)
                velocity = float(context.read("/Body", "physics:velocity").numpy()[0, 0])
            finally:
                simulation.stop()
                controlling.join(timeout=30)
            statistics = run_command_statistics(context.stage_id)
            assert (statistics["dropped_at_run_end"], statistics["failed"]) == (0, 0), statistics
            return velocity


def test_a_force_newton_applies_at_time_zero_acts_in_the_first_integrating_step_and_never_in_a_later_run() -> None:
    """Newton keeps a force applied at time zero for its first integrating step; a run stopped before it drops it."""
    context = LocalContext()
    context.create_from_string(_FORCE_SCENE)
    context.finalize()
    try:
        np.testing.assert_allclose(_newton_run_with_a_force_at_time_zero(context, 30.0, steps=1), 0.5, atol=1e-4)
        _newton_run_with_a_force_at_time_zero(context, 30.0, steps=0)
        np.testing.assert_allclose(_newton_run_with_a_force_at_time_zero(context, 0.0, steps=1), 0.0, atol=1e-6)
    finally:
        context.close()


# A fixed-base arm of two revolute joints, without gravity.
_ARM = (
    SIMULATION_STAGE_HEADER
    + """def PhysicsScene "Scene"
{
    float physics:gravityMagnitude = 0
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{"""
    + "".join(f"""
    def Cube "{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = ({x}, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}""" for name, x in (("base", 0.0), ("link1", 0.5), ("link2", 1.0)))
    + """
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }"""
    + "".join(f"""
    def PhysicsRevoluteJoint "{name}"
    {{
        rel physics:body0 = </Robot/{parent}>
        rel physics:body1 = </Robot/{child}>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
    }}""" for name, parent, child in (("joint1", "base", "link1"), ("joint2", "link1", "link2")))
    + """
}
"""
)


def test_a_later_link_wrench_filed_for_newton_before_one_step_replaces_the_pending_one() -> None:
    """Two link wrenches of one articulation filed while paused act in Newton's next step as the later one alone."""
    from isaacsim.context.local import run_command_statistics

    def run(forces: list[float]) -> np.ndarray:
        context = LocalContext()
        context.create_from_string(_ARM)
        context.finalize()
        config = PhysicsConfig()
        config.engine = "newton"
        config.engine_config = NewtonConfig(device="cpu")
        config.hierarchy_computation_model = "cpu"
        try:
            with closing(make_physics(config)) as physics:
                assert PhysicsManager.get_instance().switch_physics_engine("newton")
                with make_simulation(
                    context.stage_id,
                    startup_timeout_ns=420_000_000_000,
                    activation_timeout_ns=420_000_000_000,
                ) as simulation:
                    simulation.create()
                    simulation.attach_participant("physics", physics, position=1)
                    simulation.step_to(50_000_000)
                    names = context.read("/Robot", "articulation:link-names")
                    for force in forces:
                        # A force along y at the last link's centre turns both joints.
                        wrench = np.zeros((1, len(names[0]), 9), np.float32)
                        wrench[0, -1, 1] = force
                        wrench[0, -1, 6] = 1.0
                        context.write("/Robot", "articulation:apply-forces-and-torques-at-position", wrench)
                    simulation.step(1_000_000_000 // 60 + 1)
                    statistics = run_command_statistics(context.stage_id)
                    expected = (1, len(forces) - 1, 0)
                    assert (
                        statistics["applied"],
                        statistics["coalesced"],
                        statistics["failed"],
                    ) == expected, statistics
                    velocities = np.asarray(context.read("/Robot", "articulation:dof-velocities").numpy())
                    simulation.stop()
                    return velocities
        finally:
            context.close()

    both, later, summed = run([4.0, 6.0]), run([6.0]), run([10.0])
    assert np.abs(later).max() > 1e-3, later
    np.testing.assert_allclose(both, later, rtol=1e-4, atol=1e-6)
    assert np.abs(both - summed).max() > 1e-4, (both, summed)


_HELD_FORCES = _FORCE_SCENE + """def Points "Points"
{
    point3f[] points = [(0, 0, 0)]
    vector3f[] forces = [(1, 2, 3)]
}
"""


@pytest.mark.parametrize("phase", ["paused", "in an activation"])
@pytest.mark.parametrize("name", ["forces", "rigid-body:forces", "wrenches", "rigid-body:wrenches"])
def test_force_names_newton_does_not_apply_are_refused_while_a_simulation_runs_over_the_stage(
    name: str, phase: str
) -> None:
    """Refuse a force name Newton's catalogs do not list, single or batched, once Newton simulates the stage.

    PhysX applies these names; Newton applies `apply-forces` and `apply-forces-and-torques-at-position` instead. The
    stage would otherwise take the write as input that nothing applies, and a second write would be a write conflict.
    Before the first step no physics has attached yet, so no engine of the stage decides.

    Args:
        name: A one-step force name that Newton does not serve.
        phase: When host code writes: paused between steps, or inside a controller's activation.
    """
    from isaacsim.context.local import run_command_statistics
    from isaacsim.simulation import StatusError

    context = LocalContext()
    context.create_from_string(_HELD_FORCES)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    row = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0] if "wrenches" in name else [10.0, 0.0, 0.0]
    values = np.array([row], np.float32)
    outcomes: list[str] = []

    def write_both() -> None:
        # Twice, so that a refusal leaves nothing behind that a later write of the same key conflicts with, then in a
        # batch with a stage attribute, which the stage would otherwise take with it as one input. The stage attribute
        # the points hold, and a name of another namespace, stay the stage's input.
        held = np.array([[[7.0, 8.0, 9.0]]], np.float32)
        for write in (
            lambda: context.write("/Body", name, values),
            lambda: context.write("/Body", name, values),
            lambda: context.write_batch([(["/Points"], "forces", held), (["/Body"], name, values)]),
            lambda: context.write("/Points", "forces", held),
            lambda: context.write("/Body", "controller:forces", np.array([[1.0, 2.0, 3.0]], np.float32)),
        ):
            try:
                write()
                outcomes.append("accepted")
            except StatusError as error:
                outcomes.append(error.code.name)

    try:
        with closing(make_physics(config)) as physics:
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("controller", position=1)
                simulation.attach_participant("physics", physics, position=2)
                controller = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60)))

                def control() -> None:
                    activations = 0
                    while controller.step():
                        activations += 1
                        if activations == 2 and phase == "in an activation":
                            write_both()

                controlling = threading.Thread(target=control)
                controlling.start()
                try:
                    simulation.step(1)
                    if phase == "paused":
                        write_both()
                    simulation.step(1_000_000_000 // 60 + 1)
                    simulation.step(1_000_000_000 // 60 + 1)
                    statistics = run_command_statistics(context.stage_id)
                    velocity = context.read("/Body", "physics:velocity").numpy()[0]
                    # A stage attribute of that name on a prim that holds it is still the stage's input.
                    context.write("/Points", "forces", np.array([[[4.0, 5.0, 6.0]]], np.float32))
                finally:
                    simulation.stop()
                    controlling.join(timeout=30)
                assert not controlling.is_alive()
    finally:
        context.close()
    assert outcomes == ["NOT_SUPPORTED"] * 3 + ["accepted"] * 2, outcomes
    assert (statistics["filed"], statistics["failed"]) == (0, 0), statistics
    np.testing.assert_allclose(velocity[:2], [0.0, 0.0], atol=1e-6)


@pytest.mark.parametrize("route", ["filed", "direct"])
@pytest.mark.parametrize("values_device", ["numpy", "cpu", "cuda:0"])
@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_newton_applies_forces_given_on_any_device(device: str, values_device: str, route: str) -> None:
    """Apply a force whose values are on another device than Newton's, filed during a run or written to physics.

    Physics moves the values to the device the setter takes, as PhysX takes values from any device. A filed write that
    Newton's setter refused would be dropped when physics applied it, after the call had succeeded.

    Args:
        device: Newton's device.
        values_device: Where the written values are: a NumPy array, or a Warp array on the CPU or on CUDA.
        route: Filed through a local context while paused, or written through a physics context directly.
    """
    from isaacsim.context.local import run_command_statistics
    from isaacsim.context.physics import PhysicsContext

    if ("cuda" in device or "cuda" in values_device) and wp.get_cuda_device_count() == 0:
        pytest.skip("Needs a CUDA device")
    context = LocalContext()
    context.create_from_string(_FORCE_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device=device)
    config.hierarchy_computation_model = "cpu"
    force = np.array([[10.0, 0.0, 0.0]], np.float32)
    values = force if values_device == "numpy" else wp.array(force, device=values_device)
    try:
        with closing(make_physics(config)) as physics:
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                before = float(context.read("/Body", "physics:velocity").numpy()[0, 0])
                if route == "filed":
                    context.write("/Body", "apply-forces", values)
                else:
                    PhysicsContext().write(["/Body"], "apply-forces", values)
                simulation.step(1_000_000_000 // 60 + 1)
                statistics = run_command_statistics(context.stage_id)
                after = float(context.read("/Body", "physics:velocity").numpy()[0, 0])
                simulation.stop()
    finally:
        context.close()
    assert (statistics["applied"], statistics["failed"]) == ((1, 0) if route == "filed" else (0, 0)), statistics
    # The body of mass 1 integrates the force of 10 along x for one 1/60 s step.
    np.testing.assert_allclose(after - before, 10.0 / 60.0, atol=1e-4)


def test_force_names_are_not_refused_where_no_engine_in_this_process_simulates_the_stage() -> None:
    """Take every force name as before where no physics participant in this process simulates the stage.

    A host whose physics joined from another process has no engine of the stage to ask, so neither `forces` nor
    `apply-forces` is refused there, whatever engines the process has registered or selected: here Newton, which does
    not apply `forces`, registered and selected.
    """
    from isaacsim.physics_engines.newton import register, unregister

    context = LocalContext()
    context.create_from_string(_FORCE_SCENE)
    context.finalize()
    values = np.array([[10.0, 0.0, 0.0]], np.float32)
    registered = register(NewtonConfig(device="cpu", use_cuda_graph=False))
    try:
        assert PhysicsManager.get_instance().switch_physics_engine("newton")
        with make_simulation(
            context.stage_id,
            startup_timeout_ns=420_000_000_000,
            activation_timeout_ns=420_000_000_000,
        ) as simulation:
            simulation.create()
            simulation.attach_participant("controller", position=1)
            controller = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60)))

            def run() -> None:
                while controller.step():
                    pass

            controlling = threading.Thread(target=run)
            controlling.start()
            try:
                context.write("/Body", "forces", values)
                simulation.step(1_000_000_000 // 60 + 1)
                context.write("/Body", "apply-forces", values)
                context.write("/Body", "wrenches", np.zeros((1, 9), np.float32))
            finally:
                simulation.stop()
                controlling.join(timeout=30)
            assert not controlling.is_alive()
    finally:
        unregister(registered)
        context.close()


def test_a_configured_newton_decides_the_refused_forces_while_another_engine_is_selected() -> None:
    """Refuse `forces` and take `apply-forces` for a configured Newton participant, whatever engine is selected.

    A participant made with an engine configuration names no engine; the run's journal is bound to the simulation it
    registered, which decides, not the engine the process selects afterwards.
    """
    from isaacsim.context.local import run_command_statistics
    from isaacsim.simulation import StatusError

    context = LocalContext()
    context.create_from_string(_FORCE_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    other = registration.register_simulation(registration.SimulationBackend(), "newton-force-other")
    manager = PhysicsManager.get_instance()
    force = np.array([[10.0, 0.0, 0.0]], np.float32)
    try:
        with closing(make_physics(config)) as physics:
            assert manager.switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                before = float(context.read("/Body", "physics:velocity").numpy()[0, 0])
                try:
                    assert manager.switch_physics_engine("newton-force-other")
                    with pytest.raises(StatusError) as refused:
                        context.write("/Body", "forces", force)
                    assert refused.value.code.name == "NOT_SUPPORTED"
                    context.write("/Body", "apply-forces", force)
                finally:
                    assert manager.switch_physics_engine("newton")
                simulation.step(1_000_000_000 // 60 + 1)
                statistics = run_command_statistics(context.stage_id)
                after = float(context.read("/Body", "physics:velocity").numpy()[0, 0])
                simulation.stop()
    finally:
        registration.unregister_simulation(other)
        context.close()
    assert (statistics["applied"], statistics["failed"]) == (1, 0), statistics
    np.testing.assert_allclose(after - before, 10.0 / 60.0, atol=1e-4)


@pytest.mark.parametrize("state", ["paused", "playing"])
def test_the_first_refused_column_of_a_batch_decides_also_before_a_force_newton_does_not_apply(state: str) -> None:
    """Columns are checked in order: an earlier column's refusal wins over a later force that Newton does not apply.

    A read-only column, or a column with more rows than paths, before `forces` refuses the batch as it refuses it
    before a valid stage column, and `forces` first refuses it as unsupported.

    Args:
        state: Whether the run is paused between steps or playing when host code writes.
    """
    from isaacsim.simulation import StatusError

    context = LocalContext()
    context.create_from_string(_HELD_FORCES)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    force = (["/Body"], "forces", np.array([[10.0, 0.0, 0.0]], np.float32))
    stage_column = (["/Points"], "forces", np.array([[[7.0, 8.0, 9.0]]], np.float32))
    read_only = (["/Body"], "usd-prim-type", ["Cube"])
    extra_rows = (["/Body", "/Points"], "custom:value", np.zeros((3, 1), np.float32))
    outcomes = []

    def refusal(batch: list) -> tuple[str, str]:
        with pytest.raises(StatusError) as refused:
            context.write_batch(batch)
        return refused.value.code.name, str(refused.value)

    try:
        with closing(make_physics(config)) as physics:
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id,
                startup_timeout_ns=420_000_000_000,
                activation_timeout_ns=420_000_000_000,
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                simulation.step_to(50_000_000)
                if state == "playing":
                    simulation.play()
                try:
                    for first in (read_only, extra_rows):
                        outcomes.append((refusal([first, stage_column]), refusal([first, force])))
                    outcomes.append(refusal([force, read_only])[0])
                finally:
                    if state == "playing":
                        simulation.pause()
                assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
                simulation.stop()
                # The refusal ends with the run: after it, the force is not refused as unsupported.
                try:
                    context.write("/Body", "forces", force[2])
                    after = "accepted"
                except StatusError as error:
                    after = error.code.name
    finally:
        context.close()
    for before_stage, before_force in outcomes[:2]:
        assert before_force == before_stage
    assert outcomes[0][0][0] == "INVALID_ARGUMENT", outcomes
    assert outcomes[2] == "NOT_SUPPORTED", outcomes
    assert after != "NOT_SUPPORTED", after
