# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Exercise participant membership changes against a live single-process simulation."""

from __future__ import annotations

import threading
import time
from collections.abc import Generator, Iterator
from concurrent.futures import ThreadPoolExecutor
from typing import Any

import pytest
from isaacsim.common.interfaces import SimulationState
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import (
    PythonParticipant,
    RationalRate,
    SimulationViewContext,
    StatusCode,
    StatusError,
    make_simulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

_PERIOD = 100_000_000
_WAIT_SECONDS = 10.0


@pytest.fixture
def stage() -> Iterator[Any]:
    """Provide a small stage that outlives the simulation and the context over it.

    Yields:
        Stage.
    """
    owner = make_usd_context(Backend.OVSTAGE)
    owner.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output" {}\n')
    try:
        yield owner
    finally:
        owner.close()


@pytest.fixture
def simulation(stage: Any) -> Iterator[Any]:
    """Provide a created simulation for dynamic participant attachment.

    Args:
        stage: Stage the simulation borrows.

    Yields:
        Simulation, closed before its borrowed stage.
    """
    with make_simulation(stage.stage_id) as owner:
        owner.create()
        yield owner


@pytest.fixture
def context(stage: Any, simulation: Any) -> Iterator[Any]:
    """Provide a local context over the simulation's stage, through which the owner reads its data.

    Args:
        stage: Stage the context borrows.
        simulation: Simulation over the stage, created first.

    Yields:
        Local context, detached before the stage closes.
    """
    borrowed = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        yield borrowed
    finally:
        borrowed.close()


def test_add_and_remove_python_participant_between_steps(simulation: Any, context: Any) -> None:
    """Keep existing data and cadence while adding, retiring and closing a controller.

    Args:
        simulation: Created simulation.
        context: Local context over the simulation's stage, for data access.
    """
    producer_times = []
    observations = []
    closed = []

    def producer_task(data: Any) -> Generator[None, None, None]:
        while True:
            producer_times.append(producer.activation.time)
            data.write("/Output", "counter", [float(len(producer_times))])
            yield

    def controller_task(data: Any) -> Generator[None, None, None]:
        try:
            while True:
                observations.append(float(data.read("/Output", "counter").numpy()[0]))
                data.write("/Output", "answer", [42.0])
                yield
        finally:
            closed.append(True)

    producer = PythonParticipant(producer_task, rate=RationalRate(10))
    simulation.attach_participant("producer", producer, position=1)
    simulation.step(2 * _PERIOD)
    before = simulation.current_time
    previous_counter = float(context.read("/Output", "counter").numpy().ravel()[0])
    controller = PythonParticipant(controller_task, rate=RationalRate(10))
    simulation.attach_participant("controller", controller, position=2)
    assert simulation.current_time == before
    assert float(context.read("/Output", "counter").numpy().ravel()[0]) == previous_counter

    simulation.step(2 * _PERIOD)
    assert observations and min(observations) >= previous_counter
    assert float(context.read("/Output", "answer").numpy().ravel()[0]) == 42.0
    simulation.remove_participant("controller")
    assert closed == [True]
    count = len(observations)
    producer_count = len(producer_times)
    simulation.step(2 * _PERIOD)
    assert len(observations) == count
    assert len(producer_times) > producer_count
    assert producer_times == sorted(set(producer_times))
    assert simulation.state == SimulationState.PAUSED
    simulation.close()
    assert closed == [True]


def test_running_removal_finishes_the_current_activation(simulation: Any, context: Any) -> None:
    """Publish an admitted controller output before returning from live removal.

    Args:
        simulation: Created simulation.
        context: Local context over the simulation's stage, for data access.
    """
    controller_entered = threading.Event()
    release_controller = threading.Event()
    removal_entered = threading.Event()
    controller_closed = threading.Event()
    producer_times = []

    def producer_task(data: Any) -> Generator[None, None, None]:
        while True:
            producer_times.append(producer.activation.time)
            yield

    def controller_task(data: Any) -> Generator[None, None, None]:
        try:
            controller_entered.set()
            assert release_controller.wait(_WAIT_SECONDS)
            data.write("/Output", "final_answer", [73.0])
            while True:
                yield
        finally:
            controller_closed.set()

    def remove_controller() -> None:
        removal_entered.set()
        simulation.remove_participant("controller")

    producer = PythonParticipant(producer_task, rate=RationalRate(10))
    simulation.attach_participant("producer", producer, position=1)
    simulation.step(1)
    simulation.play()
    with ThreadPoolExecutor(max_workers=1) as workers:
        try:
            simulation.attach_participant(
                "controller", PythonParticipant(controller_task, rate=RationalRate(10)), position=2
            )
            assert controller_entered.wait(_WAIT_SECONDS)
            removal = workers.submit(remove_controller)
            assert removal_entered.wait(_WAIT_SECONDS)
            assert not removal.done()
            release_controller.set()
            removal.result(timeout=_WAIT_SECONDS)
            assert controller_closed.is_set()
            assert float(context.read("/Output", "final_answer").numpy().ravel()[0]) == 73.0
            assert simulation.state == SimulationState.RUNNING
            simulation.pause()
            deadline = time.monotonic() + _WAIT_SECONDS
            while simulation.state == SimulationState.RUNNING and time.monotonic() < deadline:
                time.sleep(0.001)
            assert simulation.state == SimulationState.PAUSED
            producer_count = len(producer_times)
            simulation.step(_PERIOD)
            assert len(producer_times) > producer_count
        finally:
            release_controller.set()
            simulation.stop()


def test_removed_application_view_cannot_rejoin(simulation: Any) -> None:
    """Retire an unstarted attachment without keeping its progress obligation or stale view.

    Args:
        simulation: Created simulation.
    """

    def keeper_task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    simulation.attach_participant("keeper", PythonParticipant(keeper_task), position=1)
    simulation.step(1)
    simulation.attach_participant("controller", position=2)
    view = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60)))
    simulation.remove_participant("controller")
    with pytest.raises(StatusError) as error:
        view.step()
    assert error.value.code == StatusCode.UNAVAILABLE
    with pytest.raises(StatusError) as error:
        simulation.attach_participant("controller", position=2)
    assert error.value.code == StatusCode.ALREADY_EXISTS
    simulation.step(_PERIOD)
    assert simulation.state == SimulationState.PAUSED


def test_repeated_membership_changes_release_the_position(simulation: Any) -> None:
    """Reuse a retired scheduling position while keeping participant identities distinct.

    Args:
        simulation: Created simulation.
    """
    executions = []
    closed = []

    def keeper_task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    def temporary_task(data: Any) -> Generator[None, None, None]:
        try:
            while True:
                executions.append(True)
                yield
        finally:
            closed.append(True)

    simulation.attach_participant("keeper", PythonParticipant(keeper_task), position=1)
    simulation.step(1)
    for index in range(3):
        count = len(executions)
        identity = f"temporary_{index}"
        simulation.attach_participant(identity, PythonParticipant(temporary_task), position=2)
        simulation.step(_PERIOD)
        assert len(executions) > count
        simulation.remove_participant(identity)
        assert len(closed) == index + 1
        held = len(executions)
        simulation.step(_PERIOD)
        assert len(executions) == held
    simulation.close()
    assert closed == [True, True, True]


def test_post_start_attachment_checks_positions_and_modes(simulation: Any) -> None:
    """Reject unsupported membership changes without disturbing the existing run.

    Args:
        simulation: Created simulation.
    """

    def keeper_task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    simulation.attach_participant("keeper", PythonParticipant(keeper_task), position=1)
    simulation.step(1)
    with pytest.raises(StatusError) as error:
        simulation.attach_participant("reactive", position=2, reactive=True, trigger_producers=["keeper"])
    assert error.value.code == StatusCode.NOT_SUPPORTED
    with pytest.raises(StatusError) as error:
        simulation.attach_participant("initializing", position=2, initialization=True)
    assert error.value.code == StatusCode.NOT_SUPPORTED
    with pytest.raises(StatusError) as error:
        simulation.remove_participant("missing")
    assert error.value.code == StatusCode.NOT_FOUND
    simulation.step(_PERIOD)
    assert simulation.state == SimulationState.PAUSED


def test_participant_cannot_remove_itself_from_its_callback(simulation: Any) -> None:
    """Reject callback removal without deadlocking or ending the participant's run.

    Args:
        simulation: Created simulation.
    """
    failures = []
    executions = []

    def task(data: Any) -> Generator[None, None, None]:
        try:
            simulation.remove_participant("controller")
        except StatusError as error:
            failures.append(error.code)
        while True:
            executions.append(True)
            yield

    simulation.attach_participant("controller", PythonParticipant(task, rate=RationalRate(10)), position=1)
    simulation.step(1)
    assert failures == [StatusCode.PRECONDITION_FAILED]
    count = len(executions)
    simulation.step(_PERIOD)
    assert len(executions) > count
    assert simulation.state == SimulationState.PAUSED


def test_pending_application_registration_does_not_stall_producer(simulation: Any) -> None:
    """Keep advancing while a dynamically registered application has not bound a view.

    Args:
        simulation: Created simulation.
    """
    executions = []

    def producer_task(data: Any) -> Generator[None, None, None]:
        while True:
            executions.append(True)
            yield

    simulation.attach_participant("producer", PythonParticipant(producer_task, rate=RationalRate(10)), position=1)
    simulation.step(1)
    simulation.attach_participant("pending", position=2)
    count = len(executions)
    with ThreadPoolExecutor(max_workers=1) as workers:
        try:
            workers.submit(simulation.step, 2 * _PERIOD).result(timeout=_WAIT_SECONDS)
            assert len(executions) > count
            simulation.remove_participant("pending")
            simulation.step(_PERIOD)
            assert simulation.state == SimulationState.PAUSED
        finally:
            simulation.stop()


@pytest.mark.parametrize("position", [0, 4_294_967_294, 4_294_967_295])
def test_attachment_rejects_positions_without_control_room(simulation: Any, position: int) -> None:
    """Reject invalid positions without creating a participant.

    Args:
        simulation: Created simulation.
        position: Invalid participant position.
    """
    with pytest.raises(StatusError) as error:
        simulation.attach_participant("invalid", position=position)
    assert error.value.code == StatusCode.INVALID_ARGUMENT


@pytest.mark.parametrize("running", [False, True], ids=["paused", "running"])
def test_mapping_grows_without_reservation_and_preserves_existing_cadence(
    simulation: Any, context: Any, running: bool
) -> None:
    """Grow through several pipeline widths while existing participants keep their timing.

    Args:
        simulation: Created simulation.
        context: Local context over the simulation's stage, for data access.
        running: Whether membership changes occur during continuous execution.
    """
    producer_times = []
    closed = []

    def producer_task(data: Any) -> Generator[None, None, None]:
        while True:
            producer_times.append(producer.activation.time)
            data.write("/Output", "counter", [float(len(producer_times))])
            yield

    producer = PythonParticipant(producer_task, rate=RationalRate(10))
    simulation.attach_participant("producer", producer, position=1)
    simulation.step(1)
    mapping = tuple(
        int(context.read("/__sp", attribute).numpy().ravel()[0])
        for attribute in ("__sp:timeZeroOrdinal", "__sp:roleCount")
    )
    if running:
        simulation.play()
    try:
        for position in (2, 17, 1000):
            entered = threading.Event()
            activations = []
            observations = []

            def controller_task(data: Any) -> Generator[None, None, None]:
                try:
                    while True:
                        activations.append(controller.activation.time)
                        observations.append(float(data.read("/Output", "counter").numpy()[0]))
                        data.write("/Output", f"command_{position}", [float(position)])
                        entered.set()
                        yield
                finally:
                    closed.append(position)

            count_before = len(producer_times)
            controller = PythonParticipant(controller_task, rate=RationalRate(10))
            identity = f"controller_{position}"
            simulation.attach_participant(identity, controller, position=position)
            if running:
                assert entered.wait(_WAIT_SECONDS)
            else:
                simulation.step(2 * _PERIOD)
            simulation.remove_participant(identity)
            assert activations and activations[0] == 0
            assert observations and min(observations) >= count_before
            assert float(context.read("/Output", f"command_{position}").numpy().ravel()[0]) == float(position)
            assert closed[-1] == position
            assert (
                tuple(
                    int(context.read("/__sp", attribute).numpy().ravel()[0])
                    for attribute in ("__sp:timeZeroOrdinal", "__sp:roleCount")
                )
                == mapping
            )
        if running:
            simulation.pause()
            deadline = time.monotonic() + _WAIT_SECONDS
            while simulation.state == SimulationState.RUNNING and time.monotonic() < deadline:
                time.sleep(0.001)
        assert simulation.state == SimulationState.PAUSED
        count_before = len(producer_times)
        simulation.step(2 * _PERIOD)
        assert len(producer_times) > count_before
        assert all(right - left == _PERIOD for left, right in zip(producer_times, producer_times[1:], strict=False))
        assert closed == [2, 17, 1000]
    finally:
        simulation.stop()


def test_application_views_take_their_first_step_after_mapping_growth(simulation: Any, context: Any) -> None:
    """Activate application-managed views at local zero after growing the running pipeline.

    Args:
        simulation: Created simulation.
        context: Local context over the simulation's stage, for data access.
    """
    keeper_times = []
    workers = []

    def keeper_task(data: Any) -> Generator[None, None, None]:
        while True:
            keeper_times.append(keeper.activation.time)
            yield

    keeper = PythonParticipant(keeper_task, rate=RationalRate(10))
    simulation.attach_participant("keeper", keeper, position=1)
    simulation.step(1)
    simulation.play()
    with ThreadPoolExecutor(max_workers=1) as control_calls:
        try:
            for position in (17, 1000):
                identity = f"application_{position}"
                simulation.attach_participant(identity, position=position)
                view = simulation.bind_view(SimulationViewContext(identity, rate=RationalRate(10)))
                first_activity = threading.Event()
                activations = []
                errors = []

                def drive_view() -> None:
                    try:
                        while view.step():
                            activations.append(view.current_time)
                            view.write("/Output", identity, [float(position)])
                            first_activity.set()
                    except StatusError as error:
                        if error.code != StatusCode.UNAVAILABLE:
                            errors.append(error)
                    except Exception as error:
                        errors.append(error)
                    finally:
                        first_activity.set()

                worker = threading.Thread(target=drive_view, daemon=True)
                workers.append(worker)
                worker.start()
                assert first_activity.wait(_WAIT_SECONDS)
                assert errors == []
                assert activations and activations[0] == 0
                control_calls.submit(simulation.remove_participant, identity).result(timeout=_WAIT_SECONDS)
                worker.join(_WAIT_SECONDS)
                assert not worker.is_alive()
                assert errors == []
                assert float(context.read("/Output", identity).numpy().ravel()[0]) == float(position)
                with pytest.raises(StatusError) as error:
                    view.step()
                assert error.value.code == StatusCode.UNAVAILABLE
                count_before = len(keeper_times)
                deadline = time.monotonic() + _WAIT_SECONDS
                while len(keeper_times) == count_before and time.monotonic() < deadline:
                    time.sleep(0.001)
                assert len(keeper_times) > count_before
                assert simulation.state == SimulationState.RUNNING
            assert all(right - left == _PERIOD for left, right in zip(keeper_times, keeper_times[1:], strict=False))
        finally:
            simulation.stop()
            for worker in workers:
                worker.join(_WAIT_SECONDS)
