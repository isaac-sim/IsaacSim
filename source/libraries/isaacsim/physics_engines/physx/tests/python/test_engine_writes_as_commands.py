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

"""Engine writes during a run are commands that PhysX applies before its next step, from the run's start to its end."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Generator
from contextlib import contextmanager
from typing import Any

import isaacsim.physics_engines.physx as physx
import numpy as np
import pytest
import warp as wp
from isaacsim.context.local import LocalContext, make_local_context, run_command_statistics
from isaacsim.context.physics import make_physics_context
from isaacsim.context.usd import Backend
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import (
    PythonParticipant,
    RationalRate,
    SimulationState,
    SimulationViewContext,
    StatusCode,
    StatusError,
    make_simulation,
)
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
def Cube "Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 1
    float physics:mass = 2
    double3 xformOp:translate = (5, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

_RATE = RationalRate(60)
# A step of at least one physics period: 1/60 s rounded down ends just before physics' step time, rounded up.
_STEP_NS = 1_000_000_000 // 60 + 1


def _velocity(x: float) -> np.ndarray:
    return np.array([[x, 2.0 * x, 0.0]], np.float32)


def _statistics(context: LocalContext) -> dict[str, int]:
    return run_command_statistics(context.stage_id)


def _balanced(statistics: dict[str, int]) -> bool:
    """Every filed write that coalescing kept is accounted for exactly once: applied, failed or dropped."""
    kept = statistics["filed"] - statistics["coalesced"]
    settled = (
        statistics["applied"]
        + statistics["failed"]
        + statistics["dropped_at_run_end"]
        + statistics["dropped_at_detach"]
        + statistics["pending"]
    )
    return kept == settled


def _is_running_refusal(error: StatusError) -> bool:
    return error.code == StatusCode.PRECONDITION_FAILED and bool(dict(error.details).get("simulation_running"))


def _wait_for(condition: Callable[[], bool], timeout: float = 30.0) -> bool:
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            return False
        time.sleep(0.001)
    return True


def _open() -> LocalContext:
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    return context


def test_a_write_while_paused_is_filed_and_applied_before_physics_next_step() -> None:
    """File an engine write while a run is paused; the engine holds the old value until physics' next step."""
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            old = context.read("/Cube", "physics:velocity").numpy()
            context.write("/Cube", "physics:velocity", _velocity(1.0))
            statistics = _statistics(context)
            assert (
                statistics["filed"],
                statistics["pending"],
                statistics["applied"],
            ) == (1, 1, 0), statistics
            np.testing.assert_array_equal(context.read("/Cube", "physics:velocity").numpy(), old)
            # A later write of the same field and bodies supersedes the pending one.
            context.write("/Cube", "physics:velocity", _velocity(3.0))
            statistics = _statistics(context)
            assert (
                statistics["filed"],
                statistics["coalesced"],
                statistics["pending"],
            ) == (2, 1, 1), statistics
            simulation.step(_STEP_NS)
            statistics = _statistics(context)
            assert (statistics["pending"], statistics["applied"]) == (0, 1), statistics
            np.testing.assert_allclose(
                context.read("/Cube", "physics:velocity").numpy()[0, :2],
                [3.0, 6.0],
                atol=1e-4,
            )
            simulation.stop()
            assert _balanced(_statistics(context))
    finally:
        context.close()


@pytest.mark.parametrize("running", [False, True], ids=["paused", "running"])
def test_an_empty_batch_during_a_run_writes_nothing_and_files_nothing(running: bool) -> None:
    """An empty batch is a no-op during a bound run, as it is without a run.

    Args:
        running: Whether the run plays during the write, or is paused.
    """
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            if running:
                simulation.play()
            try:
                context.write_batch([])
            finally:
                if running:
                    simulation.pause()
                    assert simulation.wait_until_paused(timeout_ns=30_000_000_000)
            assert _statistics(context)["filed"] == 0
            simulation.stop()
    finally:
        context.close()


def test_equal_writes_through_two_contexts_on_one_stage_share_a_key() -> None:
    """Writes key their path lists by content, so two contexts on one stage coalesce as one context does."""
    context = _open()
    other = make_local_context(context.stage_id, Backend.OVSTAGE)
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            context.write("/Cube", "forces", np.array([[10.0, 0.0, 0.0]], np.float32))
            other.write("/Cube", "forces", np.array([[20.0, 0.0, 0.0]], np.float32))
            statistics = _statistics(context)
            assert (statistics["filed"], statistics["coalesced"], statistics["pending"]) == (2, 1, 1), statistics
            simulation.stop()
    finally:
        other.close()
        context.close()


def _settle_three_writes(filed: bool, enabled: bool) -> tuple[int, int, np.ndarray]:
    """Write a velocity, enable or disable the body's simulation, and write another velocity while paused.

    Args:
        filed: Whether the writes are filed through the stage or made on the engine directly.
        enabled: The simulation flag of the middle write; the body starts with the opposite one.

    Returns:
        The writes applied and the writes failed, and the body's velocity after one step.
    """
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            if enabled:
                context.write("/Cube", "physics:rigidBodyEnabled", np.array([False]))
                simulation.step(_STEP_NS)
            start = _statistics(context)
            engine = make_physics_context()
            applied = failed = 0
            for name, value in (
                ("physics:velocity", _velocity(1.0)),
                ("physics:rigidBodyEnabled", np.array([enabled])),
                ("physics:velocity", _velocity(2.0)),
            ):
                if filed:
                    context.write("/Cube", name, value)
                    continue
                try:
                    engine.write(["/Cube"], name, value)
                    applied += 1
                except StatusError:
                    failed += 1
            simulation.step(_STEP_NS)
            if filed:
                statistics = _statistics(context)
                assert statistics["coalesced"] == start["coalesced"], statistics
                applied = statistics["applied"] - start["applied"]
                failed = statistics["failed"] - start["failed"]
            velocity = context.read("/Cube", "physics:velocity").numpy()
            simulation.stop()
            return applied, failed, velocity
    finally:
        context.close()


@pytest.mark.parametrize("enabled", [False, True], ids=["disable", "enable"])
def test_writes_across_enabling_or_disabling_a_body_apply_as_the_same_writes_made_live(enabled: bool) -> None:
    """A write that enables or disables a body's simulation is a barrier: no write is combined across it.

    The second velocity is not combined with the first, so each applies on its side of the flag, as it does live.

    Args:
        enabled: The simulation flag written between the two velocities.
    """
    live = _settle_three_writes(filed=False, enabled=enabled)
    filed = _settle_three_writes(filed=True, enabled=enabled)
    assert filed[:2] == live[:2] == (2, 1), (filed, live)
    np.testing.assert_allclose(filed[2], live[2], atol=1e-4)


def test_wake_ups_of_different_bodies_filed_before_one_step_wake_each_body() -> None:
    """A wake-up's values select the bodies it wakes, so a later wake-up of other bodies never supersedes it."""
    context = _open()
    bodies = ["/Cube", "/Other"]
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            context.write(bodies, "rigid-body:put-to-sleep", np.zeros(1, np.int32))
            simulation.step(_STEP_NS)
            asleep = context.read(bodies, "rigid-body:transforms").numpy()[:, 2]
            for index in (0, 1):
                context.write(bodies, "rigid-body:wake-up", np.array([index], np.int32))
            statistics = _statistics(context)
            assert (statistics["coalesced"], statistics["pending"]) == (0, 2), statistics
            for _ in range(3):
                simulation.step(_STEP_NS)
            # Both bodies fall under gravity once awake.
            fallen = asleep - context.read(bodies, "rigid-body:transforms").numpy()[:, 2]
            assert np.all(fallen > 1e-3), fallen
            simulation.stop()
    finally:
        context.close()


def test_a_pose_the_engine_refuses_when_applied_fails_then_and_drops_the_pending_pose_it_superseded() -> None:
    """Pin the documented gap: values only the engine refuses are refused when physics applies the write.

    PhysX refuses a zero quaternion inside its setter, so the call files it, it supersedes the valid pending pose of the
    same key, and physics counts it as failed: the valid rotation never reaches the engine.
    """
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            before = context.read("/Cube", "rigid-body:transforms").numpy()
            valid = np.array([[3.0, 0.0, 2.0, 0.0, 0.0, 0.7071068, 0.7071068]], np.float32)
            context.write("/Cube", "rigid-body:transforms", valid)
            context.write("/Cube", "rigid-body:transforms", np.array([[3.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0]], np.float32))
            statistics = _statistics(context)
            assert (statistics["filed"], statistics["coalesced"], statistics["pending"]) == (2, 1, 1), statistics
            simulation.step(_STEP_NS)
            statistics = _statistics(context)
            assert (statistics["applied"], statistics["failed"], statistics["pending"]) == (0, 1, 0), statistics
            # The valid pose's rotation is lost: the body keeps its old orientation (the engine may have applied the
            # refused write's position, as a failed batch may be applied in part).
            np.testing.assert_allclose(
                context.read("/Cube", "rigid-body:transforms").numpy()[0, 3:], before[0, 3:], atol=1e-4
            )
            simulation.stop()
    finally:
        context.close()


def test_a_write_after_the_run_stopped_reaches_the_engine_directly_and_nothing_is_dropped() -> None:
    """Stop a run with nothing pending, then write: the write takes the direct route and files nothing."""
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            context.write("/Cube", "physics:velocity", _velocity(1.0))
            simulation.step(_STEP_NS)
            simulation.stop()
            before = _statistics(context)
            assert before["dropped_at_run_end"] == 0, before
            try:
                context.write("/Cube", "physics:velocity", _velocity(2.0))
            except StatusError as error:
                # After the run, the write takes today's route: it is never filed.
                assert error.code != StatusCode.PRECONDITION_FAILED or not _is_running_refusal(error), error
            assert _statistics(context) == before
    finally:
        context.close()


# Writes the racing test files before it stops the run, about as many as a 50 ms head start used to give.
_RACING_FILED = 100


def test_writes_racing_the_end_of_a_run_are_filed_and_counted_once_or_take_the_direct_route() -> None:
    """Write from a thread while the run stops: each write is filed and settled once, or reaches the direct route."""
    context = _open()
    errors: list[BaseException] = []
    written = 0
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            simulation.play()
            stop = threading.Event()

            def write() -> None:
                nonlocal written
                index = 0
                while not stop.is_set() or index < 50:
                    try:
                        # Two fields, so some writes stay pending beside a coalesced one.
                        path = "/Cube" if index % 2 else "/Other"
                        context.write(path, "physics:velocity", _velocity(float(index)))
                        written += 1
                    except StatusError as error:
                        if not _is_running_refusal(error):
                            errors.append(error)
                    except BaseException as error:  # noqa: BLE001 - reported by the test thread
                        errors.append(error)
                    index += 1
                    if index > 5000:
                        break

            writer = threading.Thread(target=write)
            writer.start()
            try:
                # Stop once the writer has filed enough writes that some coalesce and some are still pending when the
                # run ends, not after a fixed time: a write completing after stop() takes the direct route uncounted,
                # so a late writer could leave nothing filed.
                racing = _wait_for(lambda: _statistics(context)["filed"] >= _RACING_FILED or bool(errors))
                simulation.stop()
            finally:
                stop.set()
                writer.join(timeout=60)
            assert racing, (_statistics(context), errors)
            assert not writer.is_alive()
            # The counters of a run stay readable until its simulation closes.
            statistics = _statistics(context)
        assert not errors, errors
        assert statistics["filed"] >= _RACING_FILED, statistics
        assert statistics["filed"] <= written, (statistics, written)
        assert statistics["pending"] == 0, statistics
        assert _balanced(statistics), statistics
    finally:
        context.close()


class _FailingController(PythonParticipant):
    """A participant before physics that files an engine write in its activation, then fails the run."""

    def __init__(self, context: LocalContext) -> None:
        def task(_data: Any) -> Generator[None, None, None]:
            context.write("/Cube", "physics:velocity", _velocity(1.0))
            raise RuntimeError("the controller fails the run")
            yield  # Unreachable: makes the task a generator.

        super().__init__(task, rate=_RATE)


def test_a_failed_run_drops_its_pending_writes_and_counts_them() -> None:
    """A participant files a write and fails the run before physics steps: the write is dropped, counted once."""
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("controller", _FailingController(context), position=1)
            simulation.attach_participant("physics", make_physics(), position=2)
            with pytest.raises(StatusError):
                simulation.step(_STEP_NS)
            assert _wait_for(lambda: _statistics(context)["dropped_at_run_end"] == 1), _statistics(context)
            statistics = _statistics(context)
            assert (
                statistics["filed"],
                statistics["applied"],
                statistics["pending"],
            ) == (1, 0, 0), statistics
            # The write after the failure is never filed.
            try:
                context.write("/Cube", "physics:velocity", _velocity(2.0))
            except StatusError:
                pass
            assert _statistics(context)["filed"] == 1
    finally:
        context.close()


def test_successive_runs_on_a_stage_file_into_their_own_journal() -> None:
    """A second run on the stage files and applies its writes; the first run's counters are not carried over."""
    context = _open()
    try:
        for run in range(2):
            with make_simulation(context.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", make_physics(), position=1)
                simulation.step_to(20 * 1_000_000)
                context.write("/Cube", "physics:velocity", _velocity(1.0 + run))
                assert _statistics(context)["filed"] == 1, (run, _statistics(context))
                simulation.step(_STEP_NS)
                assert _statistics(context)["applied"] == 1, (run, _statistics(context))
                np.testing.assert_allclose(
                    context.read("/Cube", "physics:velocity").numpy()[0, :2],
                    [1.0 + run, 2.0 + 2 * run],
                    atol=1e-4,
                )
                simulation.stop()
    finally:
        context.close()


def test_a_write_while_physics_is_suspended_waits_for_its_resume() -> None:
    """File a write while physics is suspended; it stays pending however far the run steps, until physics resumes."""
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("clock", position=1)
            simulation.attach_participant("physics", make_physics(), position=2)
            clock = simulation.bind_view(SimulationViewContext("clock", rate=_RATE))
            ticking = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
            ticking.start()
            try:
                simulation.step(_STEP_NS)
                simulation.suspend_participant("physics")
                context.write("/Cube", "physics:velocity", _velocity(1.0))
                simulation.step(3 * _STEP_NS)
                statistics = _statistics(context)
                assert (statistics["pending"], statistics["applied"]) == (1, 0), statistics
                simulation.resume_participant("physics")
                simulation.step(2 * _STEP_NS)
                statistics = _statistics(context)
                assert (statistics["pending"], statistics["applied"]) == (0, 1), statistics
                np.testing.assert_allclose(
                    context.read("/Cube", "physics:velocity").numpy()[0, :2],
                    [1.0, 2.0],
                    atol=1e-4,
                )
            finally:
                simulation.stop()
                ticking.join(timeout=30)
    finally:
        context.close()


def test_a_write_after_physics_stays_pending_across_a_bounded_step_until_the_next() -> None:
    """A participant after physics files a write in its activation; the bounded step returns with it pending."""
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.attach_participant("observer", position=2)
            observer = simulation.bind_view(SimulationViewContext("observer", rate=_RATE))
            written = threading.Event()

            def observe() -> None:
                first = True
                while observer.step():
                    if first:
                        context.write("/Cube", "physics:velocity", _velocity(1.0))
                        written.set()
                        first = False

            observing = threading.Thread(target=observe)
            observing.start()
            try:
                # Up to just before physics' second step, so the bounded step ends after the observer's first activation.
                simulation.step(_STEP_NS - 2)
                assert written.wait(timeout=30)
                statistics = _statistics(context)
                assert (statistics["pending"], statistics["applied"]) == (1, 0), statistics
                simulation.step(_STEP_NS)
                assert _statistics(context)["applied"] == 1, _statistics(context)
            finally:
                simulation.stop()
                observing.join(timeout=30)
    finally:
        context.close()


def test_a_controller_at_twice_physics_rate_files_every_write_and_physics_applies_the_latest() -> None:
    """A controller at 120 Hz writes each activation; physics at 60 Hz applies the latest of each pair."""
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("controller", position=1)
            simulation.attach_participant("physics", make_physics(), position=2)
            controller = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(120)))
            commands: list[float] = []

            def control() -> None:
                while controller.step():
                    commands.append(float(len(commands)))
                    context.write("/Cube", "physics:velocity", _velocity(commands[-1]))

            controlling = threading.Thread(target=control)
            controlling.start()
            try:
                simulation.step(10 * _STEP_NS)
            finally:
                simulation.stop()
                controlling.join(timeout=30)
            statistics = _statistics(context)
        assert statistics["filed"] == len(commands), (statistics, len(commands))
        assert statistics["coalesced"] > 0, statistics
        assert statistics["failed"] == 0, statistics
        assert _balanced(statistics), statistics
    finally:
        context.close()


def test_a_second_physx_participant_fails_the_start_and_the_ended_run_files_nothing() -> None:
    """Attach two PhysX participants to one stage: the start fails, so the run ends and a write reaches PhysX at once.

    PhysX takes one attachment per engine, so its second participant fails the run's start before any binding is
    refused; the refusal of a second attachment (one binding per run) is covered with two engines in the physics
    manager's C++ tests. Once the run has ended, its journal files nothing: the write is applied to the engine directly,
    so a read returns it at once.
    """
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.attach_participant("physics_2", make_physics(), position=2)
            with pytest.raises(StatusError) as refused:
                simulation.step_to(20 * 1_000_000)
            assert "already attached" in str(refused.value), refused.value
            assert simulation.state == SimulationState.FAILED
            context.write("/Cube", "physics:velocity", _velocity(1.0))
            np.testing.assert_allclose(context.read("/Cube", "physics:velocity").numpy(), _velocity(1.0))
            statistics = _statistics(context)
            assert (statistics["filed"], statistics["applied"], statistics["pending"]) == (0, 0, 0), statistics
    finally:
        context.close()


def test_running_writes_from_several_threads_are_all_settled() -> None:
    """Several threads write while the run plays; at the end every kept write is applied, failed or dropped once."""
    context = _open()
    errors: list[BaseException] = []
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            simulation.play()
            try:
                assert simulation.state == SimulationState.RUNNING

                def write(path: str) -> None:
                    try:
                        for index in range(200):
                            context.write(path, "physics:velocity", _velocity(float(index)))
                    except BaseException as error:  # noqa: BLE001 - reported by the test thread
                        errors.append(error)

                writers = [threading.Thread(target=write, args=(path,)) for path in ("/Cube", "/Other")]
                for writer in writers:
                    writer.start()
                for writer in writers:
                    writer.join(timeout=60)
                assert _wait_for(lambda: _statistics(context)["pending"] == 0), _statistics(context)
            finally:
                simulation.pause()
            assert simulation.wait_until_paused(timeout_ns=30_000_000_000)
            simulation.stop()
            statistics = _statistics(context)
        assert not errors, errors
        assert statistics["filed"] == 400, statistics
        assert _balanced(statistics), statistics
        assert statistics["dropped_at_run_end"] == 0, statistics
    finally:
        context.close()


# A fixed-base arm of two driven revolute joints, for the call-time checks of articulation writes.
_ARM = (
    SIMULATION_STAGE_HEADER
    + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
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
    def PhysicsRevoluteJoint "{name}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {{
        rel physics:body0 = </Robot/{parent}>
        rel physics:body1 = </Robot/{child}>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
        float drive:angular:physics:stiffness = 50
        float drive:angular:physics:damping = 5
    }}""" for name, parent, child in (("joint1", "base", "link1"), ("joint2", "link1", "link2")))
    + """
}
"""
)

_ZEROS = np.zeros((1, 3), np.float32)

# Each check of an engine write, the columns that fail it (one column is a single write), and the code it fails with.
_CALL_TIME_CHECKS: dict[str, tuple[list[tuple[Any, str, Any]], StatusCode]] = {
    "a prim written twice": (
        [(["/Robot/link1", "/Robot/link1"], "physics:velocity", np.zeros((2, 3), np.float32))],
        StatusCode.WRITE_CONFLICT,
    ),
    "rows that do not match the prims": (
        [(["/Robot/link1", "/Robot/link2"], "physics:velocity", np.zeros((3, 3), np.float32))],
        StatusCode.INVALID_ARGUMENT,
    ),
    "values that are not numbers": (
        [("/Robot", "articulation:dof-position-targets", ["a", "b"])],
        StatusCode.INVALID_ARGUMENT,
    ),
    "a read-only attribute": (
        [("/Robot", "articulation:dof-positions:shape", np.zeros((1, 2), np.float32))],
        StatusCode.INVALID_ARGUMENT,
    ),
    "a masked update of the wrong width": (
        [("/Robot", "articulation:dof-position-targets:masked", _ZEROS)],
        StatusCode.INVALID_ARGUMENT,
    ),
    "a partial pose of more rows than prims": (
        [(["/Robot/link1"], "rigid-body:transforms", np.zeros((2, 3), np.float32))],
        StatusCode.INVALID_ARGUMENT,
    ),
    "a batch of two partial poses": (
        [(["/Robot/link1"], "rigid-body:transforms", _ZEROS), (["/Robot/link2"], "rigid-body:transforms", _ZEROS)],
        StatusCode.NOT_SUPPORTED,
    ),
}


def _write_columns(context: LocalContext, columns: list[tuple[Any, str, Any]]) -> None:
    if len(columns) == 1:
        context.write(*columns[0])
    else:
        context.write_batch(columns)


@pytest.mark.parametrize("route", ["paused", "running", "running batch"])
@pytest.mark.parametrize("check", sorted(_CALL_TIME_CHECKS))
def test_a_write_physics_would_refuse_fails_at_the_call_with_the_code_it_has_after_the_run(
    check: str, route: str
) -> None:
    """During a bound run, a write fails its check at the call, files nothing, and fails as it does after the run.

    Args:
        check: The check the write fails.
        route: Whether the run is paused or plays during the write, and for a playing run, whether the columns are
            written with a valid column of another prim as one batch.
    """
    columns, code = _CALL_TIME_CHECKS[check]
    if route == "running batch":
        columns = [*columns, (["/Robot/link2"], "physics:angularVelocity", _ZEROS)]
    context = LocalContext()
    context.create_from_string(_ARM)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            filed = _statistics(context)["filed"]
            if route != "paused":
                simulation.play()
            try:
                with pytest.raises(StatusError) as during:
                    _write_columns(context, columns)
            finally:
                if route != "paused":
                    simulation.pause()
                    assert simulation.wait_until_paused(timeout_ns=30_000_000_000)
            assert _statistics(context)["filed"] == filed
            simulation.stop()
            with pytest.raises(StatusError) as after:
                _write_columns(context, columns)
        if route != "running batch":
            assert during.value.code == code, during.value
        assert (during.value.code, dict(during.value.details)) == (after.value.code, dict(after.value.details))
    finally:
        context.close()


# The values a force is written with, and the scene: CPU dynamics with CPU or CUDA values, or a DirectGPU scene.
_FORCE_ROUTES = ["cpu", "cpu_cuda_values", "direct_gpu"]

# Two force writes filed before one step, each (paths, name, x per path), and the force along x that acts on /Cube and
# on /Other after the step with CPU dynamics, and on a DirectGPU scene, where PhysX's setter replaces each written
# body's force within a step.
_FORCE_SHAPES = {
    "one body twice": ([(["/Cube"], "forces", [10.0]), (["/Cube"], "forces", [20.0])], (20.0, 0.0), (20.0, 0.0)),
    "one body twice, wrench": (
        [(["/Cube"], "wrenches", [10.0]), (["/Cube"], "wrenches", [20.0])],
        (20.0, 0.0),
        (20.0, 0.0),
    ),
    "one body twice, at a position": (
        [
            (["/Cube"], "rigid-body:apply-forces-and-torques-at-position", [10.0]),
            (["/Cube"], "rigid-body:apply-forces-and-torques-at-position", [20.0]),
        ],
        (20.0, 0.0),
        (20.0, 0.0),
    ),
    "a selection twice": (
        [(["/Cube", "/Other"], "forces", [10.0, 4.0]), (["/Cube", "/Other"], "forces", [20.0, 6.0])],
        (20.0, 6.0),
        (20.0, 6.0),
    ),
    "two bodies": ([(["/Cube"], "forces", [10.0]), (["/Other"], "forces", [20.0])], (10.0, 20.0), (10.0, 20.0)),
    # Controls: writes of other keys are all applied, and PhysX CPU adds what a DirectGPU scene replaces.
    "a partly overlapping selection": (
        [(["/Cube", "/Other"], "forces", [10.0, 4.0]), (["/Cube"], "forces", [20.0])],
        (30.0, 4.0),
        (20.0, 4.0),
    ),
    "another name of the field": (
        [(["/Cube"], "forces", [10.0]), (["/Cube"], "apply-forces", [20.0])],
        (30.0, 0.0),
        (20.0, 0.0),
    ),
}

_CENTERS = {"/Cube": (0.0, 0.0, 2.0), "/Other": (5.0, 0.0, 2.0)}


def _force_values(paths: list[str], name: str, xs: list[float], device: str) -> wp.array:
    """Force rows along x; the wrench forms carry no torque and each body's centre as their position."""
    if "wrench" in name or "at-position" in name:
        rows = [[x, 0.0, 0.0, 0.0, 0.0, 0.0, *_CENTERS[path]] for path, x in zip(paths, xs, strict=True)]
    else:
        rows = [[x, 0.0, 0.0] for x in xs]
    return wp.array(np.array(rows, np.float32), device=device)


@contextmanager
def _force_scene(route: str) -> Generator[tuple[LocalContext, Any, str], None, None]:
    """Open both cubes without gravity on the route's dynamics, with a run paused before an integrating step.

    Args:
        route: One of `_FORCE_ROUTES`.

    Yields:
        The context, the simulation and the device of the values to write.
    """
    if route != "cpu" and wp.get_cuda_device_count() == 0:
        pytest.skip("CUDA values and DirectGPU scenes need a CUDA device")
    scene = _SCENE.replace("physics:gravityMagnitude = 9.81", "physics:gravityMagnitude = 0")
    direct_gpu = route == "direct_gpu"
    ordinal = physx.get_tensor_device_ordinal()
    if direct_gpu:
        scene = scene.replace("enableGPUDynamics = false", "enableGPUDynamics = true").replace('"MBP"', '"GPU"')
        physx.set_suppress_readback(True)
        physx.set_tensor_device_ordinal(0)
    context = LocalContext()
    context.create_from_string(scene)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            # Transform publication needs the engine's output on the CPU, which the DirectGPU mode does not keep.
            config = PhysicsConfig()
            config.publish_transforms = not direct_gpu
            simulation.attach_participant("physics", make_physics(config), position=1)
            simulation.step_to(20 * 1_000_000)
            yield context, simulation, "cpu" if route == "cpu" else "cuda:0"
            simulation.stop()
    finally:
        context.close()
        if direct_gpu:
            physx.set_tensor_device_ordinal(ordinal)
            physx.set_suppress_readback(False)


def _velocities_x(context: LocalContext) -> np.ndarray:
    return np.array([np.asarray(context.read(path, "physics:velocity").numpy())[0, 0] for path in _CENTERS])


def _forces_acted(context: LocalContext, simulation: Any, before: np.ndarray) -> np.ndarray:
    """Step once and return the force along x that acted on /Cube (mass 1) and on /Other (mass 2)."""
    simulation.step(_STEP_NS)
    return (_velocities_x(context) - before) * np.array([1.0, 2.0]) / _DT


@pytest.mark.parametrize("shape", sorted(_FORCE_SHAPES))
@pytest.mark.parametrize("route", _FORCE_ROUTES)
def test_a_later_force_of_the_same_name_and_selection_replaces_the_pending_one(route: str, shape: str) -> None:
    """File two force writes while paused: a later one of the same name and path list replaces the pending one.

    Forces of other keys (other bodies, a partly overlapping selection, another name of the field) are all applied:
    PhysX CPU adds them, and a DirectGPU scene's setter replaces each written body's force within a step.

    Args:
        route: CPU dynamics with CPU or CUDA values, or a DirectGPU scene.
        shape: The two writes, from `_FORCE_SHAPES`.
    """
    writes, on_cpu, on_direct_gpu = _FORCE_SHAPES[shape]
    replaced = int(writes[0][:2] == writes[1][:2])
    with _force_scene(route) as (context, simulation, device):
        before = _velocities_x(context)
        for paths, name, xs in writes:
            context.write(paths, name, _force_values(paths, name, xs, device))
        statistics = _statistics(context)
        assert (statistics["filed"], statistics["coalesced"], statistics["pending"]) == (2, replaced, 2 - replaced)
        acted = _forces_acted(context, simulation, before)
        statistics = _statistics(context)
        assert (statistics["applied"], statistics["failed"]) == (2 - replaced, 0), statistics
        np.testing.assert_allclose(acted, on_direct_gpu if route == "direct_gpu" else on_cpu, atol=1e-2)


@pytest.mark.parametrize("route", _FORCE_ROUTES)
def test_a_later_force_replaces_the_pending_one_across_a_state_write_but_not_across_a_barrier(route: str) -> None:
    """A velocity write between two forces to one body leaves the replacement; enabling a body's simulation keeps both.

    Args:
        route: CPU dynamics with CPU or CUDA values, or a DirectGPU scene.
    """
    with _force_scene(route) as (context, simulation, device):
        before = _velocities_x(context)
        context.write("/Cube", "forces", _force_values(["/Cube"], "forces", [10.0], device))
        context.write("/Other", "physics:velocity", wp.array(np.zeros((1, 3), np.float32), device=device))
        context.write("/Cube", "forces", _force_values(["/Cube"], "forces", [20.0], device))
        assert _statistics(context)["coalesced"] == 1
        np.testing.assert_allclose(_forces_acted(context, simulation, before)[0], 20.0, atol=1e-2)

        before = _velocities_x(context)
        context.write("/Cube", "forces", _force_values(["/Cube"], "forces", [10.0], device))
        # A barrier: enabling the other body's simulation changes how the engine takes the writes after it.
        context.write("/Other", "physics:rigidBodyEnabled", np.array([True]))
        context.write("/Cube", "forces", _force_values(["/Cube"], "forces", [20.0], device))
        assert _statistics(context)["coalesced"] == 1
        # Both forces are applied: PhysX CPU adds them, and a DirectGPU scene's setter keeps the later one.
        expected = 20.0 if route == "direct_gpu" else 30.0
        np.testing.assert_allclose(_forces_acted(context, simulation, before)[0], expected, atol=1e-2)


_DT = 1.0 / 60.0


def _forces(x: float) -> np.ndarray:
    return np.array([[x, 0.0, 0.0]], np.float32)


def _wrench(force_x: float, at: tuple[float, float, float]) -> np.ndarray:
    """A force along x applied at a world position, packed as force, torque and position."""
    return np.array([[force_x, 0.0, 0.0, 0.0, 0.0, 0.0, *at]], np.float32)


def test_forces_filed_before_one_step_act_in_it_and_each_at_its_ordered_point() -> None:
    """Forces, an alias and a wrench filed while paused act in the next step, beside a velocity and a pose write.

    Each `forces` write replaces the pending one, also the last, filed after the velocity write; the alias and the
    wrench have other keys, and PhysX adds them up, as it adds live writes. The wrench's torque is taken about the
    centre of mass where the body is when the wrench is applied: a pose written after it moves the body but leaves its
    torque as is.
    """
    context = _open()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20 * 1_000_000)
            center = context.read("/Cube", "rigid-body:transforms").numpy()[0, :3]
            context.write("/Cube", "forces", _forces(10.0))
            context.write("/Cube", "forces", _forces(20.0))
            context.write("/Cube", "apply-forces", _forces(5.0))
            # 1 above the centre of mass: the torque about it is (0, 7, 0).
            context.write("/Cube", "wrenches", _wrench(7.0, (center[0], center[1], center[2] + 1.0)))
            context.write("/Cube", "physics:velocity", np.array([[0.0, 1.0, 0.0]], np.float32))
            context.write("/Cube", "forces", _forces(3.0))
            # Taken about the moved centre of mass, the wrench's torque would be (0, -14, 0).
            moved = np.array([[center[0], center[1], center[2] + 3.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
            context.write("/Cube", "rigid-body:transforms", moved)
            statistics = _statistics(context)
            assert (statistics["filed"], statistics["coalesced"], statistics["pending"]) == (7, 2, 5), statistics
            simulation.step(_STEP_NS)
            statistics = _statistics(context)
            assert (statistics["applied"], statistics["failed"], statistics["pending"]) == (5, 0, 0), statistics
            velocities = context.read("/Cube", "rigid-body:velocities").numpy()[0]
            # The body of mass 1 integrates 5 + 7 + 3 along x for one step from the written velocity.
            np.testing.assert_allclose(velocities[:2], [15.0 * _DT, 1.0], atol=1e-4)
            assert velocities[4] > 0.0, velocities
            simulation.stop()
    finally:
        context.close()


def _run_with_a_force_at_time_zero(context: LocalContext, force: float, steps: int) -> np.ndarray:
    """Run once: a controller before physics writes a force in its time-zero activation, then the run steps."""
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("controller", position=1)
        simulation.attach_participant("physics", make_physics(), position=2)
        controller = simulation.bind_view(SimulationViewContext("controller", rate=_RATE))

        def control() -> None:
            first = True
            while controller.step():
                if first and force:
                    context.write("/Cube", "forces", _forces(force))
                first = False

        controlling = threading.Thread(target=control)
        controlling.start()
        try:
            # 1 ns reaches time zero, which physics does not integrate.
            simulation.step(1)
            statistics = _statistics(context)
            assert (statistics["applied"], statistics["pending"]) == (1 if force else 0, 0), statistics
            for _ in range(steps):
                simulation.step(_STEP_NS)
            velocity = context.read("/Cube", "physics:velocity").numpy()[0]
        finally:
            simulation.stop()
            controlling.join(timeout=30)
        statistics = _statistics(context)
        assert (statistics["dropped_at_run_end"], statistics["failed"]) == (0, 0), statistics
        return velocity


def test_a_force_written_at_time_zero_acts_in_the_first_integrating_step() -> None:
    """Physics applies a force filed in time zero's activations at time zero, which does not integrate, so it acts next."""
    context = _open()
    try:
        velocity = _run_with_a_force_at_time_zero(context, 30.0, steps=1)
        np.testing.assert_allclose(velocity[0], 30.0 * _DT, atol=1e-4)
    finally:
        context.close()


def test_a_force_applied_at_time_zero_of_a_run_stopped_then_is_neither_counted_nor_in_a_later_run() -> None:
    """Stop a run after time zero with a force applied but never integrated: nothing is dropped, and nothing carries over."""
    context = _open()
    try:
        _run_with_a_force_at_time_zero(context, 30.0, steps=0)
        velocity = _run_with_a_force_at_time_zero(context, 0.0, steps=1)
        np.testing.assert_allclose(velocity[0], 0.0, atol=1e-6)
    finally:
        context.close()


@pytest.mark.parametrize("direct_gpu", [False, True], ids=["cpu", "direct_gpu"])
def test_link_forces_through_a_rigid_view_and_the_articulation_view_add_up_except_on_direct_gpu(
    direct_gpu: bool,
) -> None:
    """Force one link through its rigid view and another through the articulation view, then step once.

    The two writes have different keys, so the journal applies both, in filing order. On the CPU both forces act. On a
    DirectGPU scene, the articulation view's link wrench replaces the whole articulation's force block, so only the
    second write's link is forced: forces do not add up on DirectGPU scenes.

    Args:
        direct_gpu: Run GPU dynamics with readback suppressed, instead of CPU dynamics.
    """
    if direct_gpu and wp.get_cuda_device_count() == 0:
        pytest.skip("PhysX GPU dynamics needs a CUDA device")
    scene = _ARM.replace(
        "token physxScene:broadphaseType", "float physics:gravityMagnitude = 0\n    token physxScene:broadphaseType"
    )
    device = "cpu"
    ordinal = physx.get_tensor_device_ordinal()
    if direct_gpu:
        scene = scene.replace("enableGPUDynamics = false", "enableGPUDynamics = true").replace('"MBP"', '"GPU"')
        physx.set_suppress_readback(True)
        physx.set_tensor_device_ordinal(0)
        device = "cuda:0"
    # link2 is the articulation's third link: a force along y at its centre turns both joints.
    wrench = np.zeros((1, 3, 9), np.float32)
    wrench[0, 2, 1] = 10.0
    wrench[0, 2, 6] = 1.0

    def run(link1_force: bool) -> np.ndarray:
        context = LocalContext()
        context.create_from_string(scene)
        context.finalize()
        try:
            with make_simulation(context.stage_id) as simulation:
                simulation.create()
                config = PhysicsConfig()
                # Transform publication needs the engine's output on the CPU, which the DirectGPU mode does not keep.
                config.publish_transforms = not direct_gpu
                simulation.attach_participant("physics", make_physics(config), position=1)
                simulation.step_to(20 * 1_000_000)
                if link1_force:
                    force = wp.array(np.array([[0.0, 30.0, 0.0]], np.float32), device=device)
                    context.write("/Robot/link1", "rigid-body:forces", force)
                context.write(
                    "/Robot", "articulation:apply-forces-and-torques-at-position", wp.array(wrench, device=device)
                )
                simulation.step_to(20 * 1_000_000 + _STEP_NS)
                statistics = _statistics(context)
                assert (statistics["applied"], statistics["failed"]) == (1 + int(link1_force), 0), statistics
                velocities = np.asarray(context.read("/Robot", "articulation:dof-velocities").numpy())
                simulation.stop()
                return velocities
        finally:
            context.close()

    try:
        both, second_alone = run(True), run(False)
    finally:
        if direct_gpu:
            physx.set_tensor_device_ordinal(ordinal)
            physx.set_suppress_readback(False)
    if direct_gpu:
        np.testing.assert_allclose(both, second_alone, atol=1e-6)
    else:
        assert np.abs(both - second_alone).max() > 1e-4, (both, second_alone)


@pytest.mark.parametrize("path", ["filed", "direct"])
@pytest.mark.parametrize("values_device", ["numpy", "cpu", "cuda:0"])
@pytest.mark.parametrize("route", ["cpu", "direct_gpu"])
def test_physx_applies_forces_given_on_any_device(route: str, values_device: str, path: str) -> None:
    """Apply a force from NumPy, a CPU Warp array or a CUDA Warp array, filed during a run or written to physics.

    Args:
        route: CPU dynamics, or a DirectGPU scene.
        values_device: Where the written values are.
        path: Filed through a local context while paused, or written through a physics context directly.
    """
    if values_device == "cuda:0" and wp.get_cuda_device_count() == 0:
        pytest.skip("Needs a CUDA device")
    force = np.array([[10.0, 0.0, 0.0]], np.float32)
    values = force if values_device == "numpy" else wp.array(force, device=values_device)
    with _force_scene(route) as (context, simulation, _):
        before = _velocities_x(context)
        if path == "filed":
            context.write("/Cube", "apply-forces", values)
        else:
            make_physics_context().write(["/Cube"], "apply-forces", values)
        acted = _forces_acted(context, simulation, before)
        statistics = _statistics(context)
        assert (statistics["applied"], statistics["failed"]) == ((1, 0) if path == "filed" else (0, 0)), statistics
        np.testing.assert_allclose(acted, (10.0, 0.0), atol=1e-2)


@pytest.mark.parametrize("path", ["filed", "direct"])
@pytest.mark.parametrize("route", ["cpu", "direct_gpu"])
def test_physx_wakes_bodies_selected_by_host_indices_on_any_tensor_device(route: str, path: str) -> None:
    """Wake a selected body with a NumPy index selection, filed during a run or written to physics, on either device.

    The wake-up setter selects rows on the host, so physics hands it the indices in host memory, also when PhysX
    keeps its tensors on CUDA.

    Args:
        route: CPU dynamics, or a DirectGPU scene.
        path: Filed through a local context while paused, or written through a physics context directly.
    """
    indices = np.array([0], np.int32)
    with _force_scene(route) as (context, simulation, _):
        if path == "filed":
            context.write("/Cube", "wake-up", indices)
        else:
            make_physics_context().write(["/Cube"], "wake-up", indices)
        simulation.step(_STEP_NS)
        statistics = _statistics(context)
        assert (statistics["applied"], statistics["failed"]) == ((1, 0) if path == "filed" else (0, 0)), statistics
