# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Python tasks use the same scheduling and lifetime contract as native participants."""

from __future__ import annotations

import contextlib
import os
import pathlib
import random
import subprocess
import sys
import textwrap
import threading
import time
from collections.abc import Generator, Iterator
from typing import Any

import pytest
from isaacsim.common.interfaces import Query, SimulationState
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import (
    ParticipantActivation,
    PythonParticipant,
    RationalRate,
    SimulationViewContext,
    StatusCode,
    StatusError,
    make_simulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER


@pytest.fixture
def stage() -> Iterator[Any]:
    """Provide a small stage that outlives the simulation and the context over it.

    Yields:
        Stage.
    """
    owner = make_usd_context(Backend.OVSTAGE)
    owner.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output" {\n def Xform "Child" {}\n}\n')
    try:
        yield owner
    finally:
        owner.close()


@pytest.fixture
def simulation(stage: Any) -> Iterator[Any]:
    """Provide an initialized owner over a small stage.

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


def test_exact_rate_completion_and_cleanup(simulation: Any) -> None:
    """Task yields and completion are visible only after the scheduled execution finishes.

    Args:
        simulation: Test owner.
    """
    times = []
    cleanup = []

    def task(data: Any) -> Generator[int, None, str]:
        try:
            for index in range(3):
                times.append(participant.activation.time)
                data.write("/Output", "value", [float(index)])
                yield index
            return "finished"
        finally:
            cleanup.append(True)

    participant = PythonParticipant(task, rate=RationalRate(60, 1))
    simulation.attach_participant("task", participant, position=1)
    simulation.step(1)
    assert participant.value == 0 and not participant.done
    simulation.step(50_000_000)
    assert times == [0, 16_666_667, 33_333_333]
    assert participant.done and participant.result == "finished" and participant.value is None
    assert cleanup == [True]
    simulation.step(50_000_000)
    assert len(times) == 3


def test_sparse_output_runs_every_activation(simulation: Any, context: Any) -> None:
    """A 120 Hz task can publish at 30 Hz and inspect every intermediate activation.

    Args:
        simulation: Test owner.
        context: Local context over the simulation's stage, for data access.
    """
    samples = []

    def task(view: Any) -> Generator[None, None, None]:
        while True:
            activation = participant.activation
            assert activation is not None
            assert view.output_time == (activation.time if activation.publishes_output else None)
            samples.append((activation.time, view.output_time))
            if view.output_time is None:
                with pytest.raises(StatusError) as skipped:
                    view.write("/Output", "value", [-1.0])
                assert skipped.value.code == StatusCode.PRECONDITION_FAILED
                # The missing output slot is reported before the write to an absent prim is rejected.
                with pytest.raises(StatusError) as missing:
                    view.write("/Missing", "value", [-1.0])
                assert missing.value.code == StatusCode.PRECONDITION_FAILED
                # A selection that is not a path list fails as it does on an activation with an output slot.
                with pytest.raises(StatusError) as selected:
                    view.write(Query(), "value", [-1.0])
                assert selected.value.code == StatusCode.NOT_SUPPORTED
            else:
                view.write("/Output", "value", [float(len(samples))])
            yield

    participant = PythonParticipant(task, rate=RationalRate(120))
    simulation.attach_participant("task", participant, position=1, output_rate=RationalRate(30))
    simulation.step(26_000_000)
    assert context.read("/Output", "value").numpy().ravel().tolist() == [1.0]
    simulation.step(8_000_000)
    assert context.read("/Output", "value").numpy().ravel().tolist() == [5.0]
    assert samples == [
        (0, 0),
        (8_333_333, None),
        (16_666_667, None),
        (25_000_000, None),
        (33_333_333, 33_333_333),
    ]


def test_an_output_rate_that_does_not_divide_the_rate_publishes_at_the_first_activation_of_each_slot(
    simulation: Any,
) -> None:
    """A 60 Hz task with a 25 Hz output rate publishes at the first activation at or after each 40 ms point.

    Args:
        simulation: Test owner.
    """
    activations = []

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            activation = participant.activation
            activations.append((activation.time, activation.publishes_output))
            yield

    participant = PythonParticipant(task, rate=RationalRate(60))
    simulation.attach_participant("task", participant, position=1, output_rate=RationalRate(25))
    simulation.step(1)
    simulation.step(250_000_000)
    # Every activation runs, and the first at or after each multiple of 40 ms publishes.
    assert [time_ns for time_ns, _ in activations] == [round(index * 1e9 / 60) for index in range(16)]
    published = [time_ns for time_ns, publishes in activations if publishes]
    assert published == [0, 50_000_000, 83_333_333, 133_333_333, 166_666_667, 200_000_000, 250_000_000]


def test_a_reactive_participant_with_an_output_rate_publishes_on_the_simulation_time_grid(
    simulation: Any, context: Any
) -> None:
    """A reactive consumer triggered at 100 Hz with a 30 Hz output rate publishes at the first trigger of each slot.

    Args:
        simulation: Test owner.
        context: Local context over the simulation's stage, for data access.
    """
    activations = []

    def produce(data: Any) -> Generator[None, None, None]:
        index = 0
        while True:
            data.write("/Output", "value", [float(index)])
            index += 1
            yield

    def consume(data: Any) -> Generator[None, None, None]:
        while True:
            activation = consumer.activation
            activations.append((activation.time, activation.publishes_output))
            if activation.publishes_output:
                data.write("/Output", "other", [float(activation.time)])
            else:
                with pytest.raises(StatusError) as skipped:
                    data.write("/Output", "other", [-1.0])
                assert skipped.value.code == StatusCode.PRECONDITION_FAILED
            yield

    consumer = PythonParticipant(consume)
    simulation.attach_participant("producer", PythonParticipant(produce, rate=RationalRate(100)), position=1)
    simulation.attach_participant(
        "consumer", consumer, position=2, reactive=True, trigger_producers=["producer"], output_rate=RationalRate(30)
    )
    simulation.step(1)
    simulation.step(105_000_000)
    times = [time_ns for time_ns, _ in activations]
    assert times == [10_000_000 * index for index in range(11)]
    published = [time_ns for time_ns, publishes in activations if publishes]
    assert published == [0, 40_000_000, 70_000_000, 100_000_000]
    assert context.read("/Output", "other").numpy().ravel().tolist() == [100_000_000.0]


def test_an_output_rate_follows_the_participant_timeline_across_suspension(simulation: Any) -> None:
    """A suspended task with an output rate keeps its output grid on its own continuous timeline.

    Args:
        simulation: Test owner.
    """
    activations = []

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            activation = participant.activation
            activations.append((activation.time, activation.publishes_output, activation.epoch))
            yield

    participant = PythonParticipant(task, rate=RationalRate(60))
    simulation.attach_participant("task", participant, position=1, output_rate=RationalRate(30))
    simulation.step(1)
    simulation.suspend_participant("task")
    # 40 ms puts the participant's timeline out of phase with a 30 Hz grid on simulation time.
    simulation.step(40_000_000)
    simulation.resume_participant("task")
    simulation.step(50_000_000)
    # The resumed timeline moved (epoch 1), and the grid follows it: on simulation time the first resumed activation,
    # at 40 ms, would publish.
    assert activations == [
        (0, True, 0),
        (16_666_667, False, 1),
        (33_333_333, True, 1),
        (50_000_000, False, 1),
    ]


def test_two_producers_with_different_output_rates_trigger_one_consumer_at_each_publication(
    simulation: Any, context: Any
) -> None:
    """A reactive consumer of 40 Hz and 25 Hz outputs of two 100 Hz producers activates at the union of them.

    Args:
        simulation: Test owner.
        context: Local context over the simulation's stage, for data access.
    """
    seen = []

    def producer(attribute: str) -> Any:
        def produce(data: Any) -> Generator[None, None, None]:
            while True:
                activation = participants[attribute].activation
                if activation.publishes_output:
                    data.write("/Output", attribute, [float(activation.time)])
                yield

        return produce

    def consume(data: Any) -> Generator[None, None, None]:
        while True:
            seen.append(consumer.activation.time)
            yield

    participants = {
        "value": PythonParticipant(producer("value"), rate=RationalRate(100)),
        "other": PythonParticipant(producer("other"), rate=RationalRate(100)),
    }
    consumer = PythonParticipant(consume)
    simulation.attach_participant("fast", participants["value"], position=1, output_rate=RationalRate(40))
    simulation.attach_participant("slow", participants["other"], position=2, output_rate=RationalRate(25))
    simulation.attach_participant("consumer", consumer, position=3, reactive=True, trigger_producers=["fast", "slow"])
    simulation.step(1)
    simulation.step(85_000_000)
    # Fast outputs at 0, 30, 50 and 80 ms and slow ones at 0, 40 and 80 ms; shared times trigger once.
    assert seen == [0, 30_000_000, 40_000_000, 50_000_000, 80_000_000]
    assert context.read("/Output", "value").numpy().ravel().tolist() == [80_000_000.0]
    assert context.read("/Output", "other").numpy().ravel().tolist() == [80_000_000.0]


def test_pause_and_run_until_move_a_running_run(simulation: Any) -> None:
    """A running simulation pauses, and run_until extends, pulls in or removes its target without waiting.

    Args:
        simulation: Test owner.
    """

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    def wait_for(condition: Any) -> bool:
        deadline = time.monotonic() + 10.0
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.001)
        return condition()

    def paused() -> bool:
        return simulation.state == SimulationState.PAUSED

    simulation.attach_participant("task", PythonParticipant(task, rate=RationalRate(60, 1)), position=1)
    simulation.play()
    assert wait_for(lambda: simulation.current_time >= 50_000_000)
    simulation.pause()
    assert wait_for(paused)
    held = simulation.current_time
    assert simulation.inspect_timing().active_target is None
    simulation.pause()

    with pytest.raises(StatusError) as error:
        simulation.run_until(held)
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    assert simulation.run_until(held + 100_000_000) == held + 100_000_000
    assert wait_for(paused)
    assert simulation.current_time == held + 100_000_000

    simulation.play()
    assert simulation.run_until(None) is None
    stops_at = simulation.run_until(0)
    assert stops_at >= held + 100_000_000
    assert wait_for(paused)
    assert simulation.current_time == stops_at

    simulation.stop()
    with pytest.raises(StatusError) as error:
        simulation.pause()
    assert error.value.code == StatusCode.PRECONDITION_FAILED


def test_wait_until_paused_returns_once_paused_or_at_its_timeout_or_a_stop(simulation: Any) -> None:
    """``wait_until_paused`` returns True at once while paused or after a pause, and False at its timeout or a stop.

    Args:
        simulation: Test owner.
    """

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    simulation.attach_participant("task", PythonParticipant(task, rate=RationalRate(60, 1)), position=1)
    assert simulation.wait_until_paused(timeout_ns=10_000_000_000) is True
    simulation.play()
    assert simulation.wait_until_paused(timeout_ns=20_000_000) is False
    simulation.pause()
    assert simulation.wait_until_paused(timeout_ns=10_000_000_000) is True
    assert simulation.state == SimulationState.PAUSED

    # A stop ends a wait in progress, which reports no pause.
    simulation.play()
    results: list[bool] = []
    waiter = threading.Thread(target=lambda: results.append(simulation.wait_until_paused(timeout_ns=10_000_000_000)))
    waiter.start()
    waiter.join(timeout=0.05)
    assert waiter.is_alive()
    simulation.stop()
    waiter.join(timeout=10)
    assert not waiter.is_alive()
    assert results == [False]
    assert simulation.wait_until_paused(timeout_ns=10_000_000_000) is False


def test_wait_until_paused_waits_through_changes_to_the_run_until_it_pauses(simulation: Any) -> None:
    """A wait in progress outlasts changes that another thread makes to the run without pausing it.

    Args:
        simulation: Test owner.
    """
    # An application participant that binds no view holds startup, so the run keeps running until paused.
    simulation.attach_participant("view", position=1)
    simulation.play()
    results: list[bool] = []
    waiter = threading.Thread(target=lambda: results.append(simulation.wait_until_paused(timeout_ns=10_000_000_000)))
    waiter.start()
    # A target the held run cannot reach, then none, change the run without pausing it.
    simulation.run_until(1_000_000_000)
    waiter.join(timeout=0.05)
    assert waiter.is_alive()
    simulation.run_until(None)
    waiter.join(timeout=0.05)
    assert waiter.is_alive()
    simulation.pause()
    waiter.join(timeout=10)
    assert not waiter.is_alive()
    assert results == [True]


def test_wait_until_paused_lets_other_python_threads_run(simulation: Any) -> None:
    """Another Python thread runs while the caller waits, so it can pause the run the caller waits for.

    Args:
        simulation: Test owner.
    """
    # An application participant that binds no view holds startup, so the run keeps running until paused.
    simulation.attach_participant("view", position=1)
    simulation.play()
    pauser = threading.Timer(0.1, simulation.pause)
    pauser.start()
    try:
        assert simulation.wait_until_paused(timeout_ns=5_000_000_000) is True
    finally:
        pauser.cancel()
        pauser.join(timeout=10)


def test_wait_until_paused_raises_the_failure_of_the_run(simulation: Any) -> None:
    """A failed run raises its failure from ``wait_until_paused``.

    Args:
        simulation: Test owner.
    """

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    simulation.attach_participant("task", PythonParticipant(task, rate=RationalRate(60, 1)), position=1)
    simulation.play()
    simulation.fail("Sensor disconnected")
    with pytest.raises(StatusError) as error:
        simulation.wait_until_paused(timeout_ns=10_000_000_000)
    assert error.value.code == StatusCode.INTERNAL_ERROR


def test_wait_until_paused_is_refused_inside_an_activation(simulation: Any) -> None:
    """A participant cannot wait for a pause that its own activation may hold up.

    Args:
        simulation: Test owner.
    """
    codes: list[StatusCode] = []

    def task(data: Any) -> Generator[None, None, None]:
        try:
            simulation.wait_until_paused(timeout_ns=10_000_000_000)
        except StatusError as error:
            codes.append(error.code)
        while True:
            yield

    simulation.attach_participant("task", PythonParticipant(task, rate=RationalRate(60, 1)), position=1)
    simulation.step(1)
    assert codes == [StatusCode.PRECONDITION_FAILED]


def test_wait_until_paused_is_refused_from_a_participant_close(simulation: Any) -> None:
    """A participant's ``close()`` cannot wait for a pause, since the simulation is closing.

    Args:
        simulation: Test owner.
    """
    codes: list[StatusCode] = []

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    class WaitingClose(PythonParticipant):
        def close(self) -> None:
            try:
                simulation.wait_until_paused(timeout_ns=10_000_000_000)
            except StatusError as error:
                codes.append(error.code)
            super().close()

    simulation.attach_participant("task", WaitingClose(task, rate=RationalRate(60, 1)), position=1)
    simulation.step(1)
    simulation.close()
    assert codes == [StatusCode.PRECONDITION_FAILED]


def test_a_pause_waits_for_an_open_initialization_activation(simulation: Any) -> None:
    """A pause settles only once an open initialization activation ends; until then the run is running.

    Args:
        simulation: Test owner.
    """
    entered = threading.Event()
    release = threading.Event()
    simulation.attach_participant("app", position=1, initialization=True)
    view = simulation.bind_view(SimulationViewContext("app", rate=RationalRate(60)))

    def produce() -> None:
        # Holds the initialization activation open until released.
        if view.step():
            entered.set()
            release.wait(30)
        while view.step():
            pass

    worker = threading.Thread(target=produce)
    worker.start()
    try:
        simulation.play()
        assert entered.wait(10)
        simulation.pause()
        assert simulation.state == SimulationState.RUNNING
        assert simulation.wait_until_paused(timeout_ns=200_000_000) is False
        release.set()
        assert simulation.wait_until_paused(timeout_ns=10_000_000_000)
    finally:
        release.set()
        simulation.stop()
        worker.join(timeout=30)


def test_a_pause_after_time_zero_waits_for_an_open_python_participant_activation(simulation: Any) -> None:
    """A pause after time zero stops at the end of the open activation's step and reads paused once it ends.

    Args:
        simulation: Test owner.
    """
    entered = threading.Event()
    release = threading.Event()
    held: list[int] = []

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            if participant.activation.time > 0 and not held:
                held.append(participant.activation.time)
                entered.set()
                release.wait(30)
            yield

    participant = PythonParticipant(task, rate=RationalRate(60, 1))
    simulation.attach_participant("task", participant, position=1)
    try:
        simulation.play()
        assert entered.wait(10)
        simulation.pause()
        assert simulation.state == SimulationState.RUNNING
        assert simulation.inspect_timing().active_target == held[0]
        assert simulation.wait_until_paused(timeout_ns=200_000_000) is False
        release.set()
        assert simulation.wait_until_paused(timeout_ns=10_000_000_000)
        assert simulation.current_time == held[0]
    finally:
        release.set()
        simulation.stop()


def test_suspend_preserves_task_time(simulation: Any) -> None:
    """Presentation progress while suspended must not advance the task's timeline.

    Args:
        simulation: Test owner.
    """
    times = []

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            times.append(participant.activation.time)
            yield

    participant = PythonParticipant(task)
    simulation.attach_participant("task", participant, position=1)
    simulation.step(1)
    simulation.suspend_participant("task")
    simulation.step(100_000_000)
    assert times == [0]
    simulation.resume_participant("task")
    simulation.step(1)
    assert times == [0, 16_666_667]


def test_task_failure_and_generator_cleanup(simulation: Any) -> None:
    """The runtime reports controller errors and unwinds the generator.

    Args:
        simulation: Test owner.
    """
    closed = []

    def task(data: Any) -> Generator[None, None, None]:
        try:
            yield
            raise ValueError("controller failed")
        finally:
            closed.append(True)

    participant = PythonParticipant(task)
    simulation.attach_participant("task", participant, position=1)
    with pytest.raises(Exception, match="controller failed"):
        simulation.step(20_000_000)
    assert closed == [True]


def test_shutdown_closes_unfinished_generator(simulation: Any) -> None:
    """Stopping an unfinished task runs its finalizer once.

    Args:
        simulation: Test owner.
    """
    closed = []

    def task(data: Any) -> Generator[None, None, None]:
        try:
            while True:
                yield
        finally:
            closed.append(True)

    participant = PythonParticipant(task)
    simulation.attach_participant("task", participant, position=1)
    simulation.step(1)
    simulation.close()
    assert closed == [True]
    participant.close()
    assert closed == [True]


def test_invalid_factory_fails_at_activation(simulation: Any) -> None:
    """A regular function must not silently be treated as a recurring task.

    Args:
        simulation: Test owner.
    """
    participant = PythonParticipant(lambda data: None)
    simulation.attach_participant("task", participant, position=1)
    with pytest.raises(Exception, match="generator"):
        simulation.step(1)


@pytest.mark.parametrize("rate", [(0, 1), (1, 0), (1_000_000_001, 1)])
def test_invalid_rate(rate: tuple[int, int]) -> None:
    """Reject rates that cannot describe strictly increasing nanosecond activations.

    Args:
        rate: Invalid numerator and denominator.
    """
    with pytest.raises(ValueError):
        PythonParticipant(lambda data: iter(()), rate=RationalRate(*rate))


def test_fractional_rate_matches_scheduler(simulation: Any) -> None:
    """Fractional rate activations stay on the scheduler's exact nanosecond boundaries.

    Args:
        simulation: Test owner.
    """
    times = []

    def task(data: Any) -> Generator[None, None, None]:
        for _ in range(4):
            times.append(participant.activation.time)
            yield

    rate = RationalRate(30000, 1001)
    participant = PythonParticipant(task, rate=rate)
    simulation.attach_participant("task", participant, position=1)
    simulation.step(100_100_001)
    assert times == [0, 33_366_667, 66_733_333, 100_100_000]


def test_reactive_task_runs_only_on_selected_publications(simulation: Any) -> None:
    """Coalesce sparse producer writes without consulting the consumer's fixed-rate clock.

    Args:
        simulation: Test owner.
    """
    seen = []
    closed = []

    def produce(data: Any) -> Generator[None, None, None]:
        for index in range(5):
            if index in (1, 3):
                data.write("/Output", "value", [index])
                data.write("/Output", "other", [index * 2])
            yield

    def consume(data: Any) -> Generator[None, None, None]:
        try:
            while True:
                activation = consumer.activation
                value = int(data.read("/Output", "value").numpy()[0]) if activation.time else None
                seen.append((activation.time, activation.elapsed, value))
                yield
        finally:
            closed.append(True)

    class ReactiveTask(PythonParticipant):
        def get_next_activation_time(self) -> int:
            raise AssertionError("Reactive participants must not be asked for a fixed-rate activation")

    producer = PythonParticipant(produce, rate=RationalRate(100_000_000))
    consumer = ReactiveTask(consume)
    simulation.attach_participant("producer", producer, position=1)
    simulation.attach_participant("consumer", consumer, position=2, reactive=True, trigger_producers=["producer"])
    simulation.step(45)

    assert seen == [(0, 0, None), (10, 10, 1), (30, 20, 3)]
    simulation.close()
    assert closed == [True]


def test_reactive_completion_publishes_last_output(simulation: Any, context: Any) -> None:
    """Publish writes made before a generator returns and leave later triggers without output.

    Args:
        simulation: Test owner.
        context: Local context over the simulation's stage, for data access.
    """
    seen = []

    def produce(data: Any) -> Generator[None, None, None]:
        for index in range(5):
            if index in (1, 3):
                data.write("/Output", "event", [index])
            yield

    def consume(data: Any) -> Generator[None, None, str]:
        # The initial activation precedes the first event.
        yield
        data.write("/Output", "answer", [42])
        return "finished"

    def observe(data: Any) -> Generator[None, None, None]:
        while True:
            time = observer.activation.time
            answer = int(data.read("/Output", "answer").numpy()[0]) if time else None
            seen.append((time, answer))
            yield

    producer = PythonParticipant(produce, rate=RationalRate(100_000_000))
    consumer = PythonParticipant(consume)
    observer = PythonParticipant(observe)
    simulation.attach_participant("producer", producer, position=1)
    simulation.attach_participant("consumer", consumer, position=2, reactive=True, trigger_producers=["producer"])
    simulation.attach_participant("observer", observer, position=3, reactive=True, trigger_producers=["consumer"])
    simulation.step(45)

    assert consumer.done and consumer.result == "finished"
    assert seen == [(0, None), (10, 42)]
    assert int(context.read("/Output", "answer").numpy().ravel()[0]) == 42


def test_reactive_failure_propagates_and_closes_generator(simulation: Any) -> None:
    """Report a triggered task failure through the owner and unwind its generator.

    Args:
        simulation: Test owner.
    """
    closed = []

    def produce(data: Any) -> Generator[None, None, None]:
        yield
        data.write("/Output", "event", [1])
        yield

    def consume(data: Any) -> Generator[None, None, None]:
        try:
            yield
            raise ValueError("reactive task failed")
        finally:
            closed.append(True)

    simulation.attach_participant("producer", PythonParticipant(produce, rate=RationalRate(100_000_000)), position=1)
    simulation.attach_participant(
        "consumer", PythonParticipant(consume), position=2, reactive=True, trigger_producers=["producer"]
    )
    with pytest.raises(StatusError, match="reactive task failed"):
        simulation.step(25)
    assert closed == [True]


def test_reactive_generator_closes_after_another_participant_fails(simulation: Any) -> None:
    """Close a reactive generator suspended at ``yield`` when another participant fails the run.

    Args:
        simulation: Test owner.
    """
    closed = []

    def produce(data: Any) -> Generator[None, None, None]:
        yield
        raise ValueError("producer failed")

    def consume(data: Any) -> Generator[None, None, None]:
        try:
            while True:
                yield
        finally:
            closed.append(True)

    consumer = PythonParticipant(consume)
    simulation.attach_participant("producer", PythonParticipant(produce, rate=RationalRate(100_000_000)), position=1)
    simulation.attach_participant("consumer", consumer, position=2, reactive=True, trigger_producers=["producer"])
    with pytest.raises(StatusError, match="producer failed"):
        simulation.step(25)
    simulation.close()
    assert closed == [True]


def test_reactive_participant_cannot_be_suspended(simulation: Any) -> None:
    """Reject suspension of a host-driven reactive participant.

    Args:
        simulation: Test owner.
    """

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    simulation.attach_participant("producer", PythonParticipant(task, rate=RationalRate(100_000_000)), position=1)
    simulation.attach_participant(
        "consumer", PythonParticipant(task), position=2, reactive=True, trigger_producers=["producer"]
    )
    simulation.step(1)
    with pytest.raises(StatusError) as suspended:
        simulation.suspend_participant("consumer")
    assert suspended.value.code == StatusCode.NOT_SUPPORTED
    with pytest.raises(StatusError) as resumed:
        simulation.resume_participant("consumer")
    assert resumed.value.code == StatusCode.NOT_SUPPORTED


def test_reactive_attachment_validates_trigger_configuration(simulation: Any) -> None:
    """Reject misplaced and unknown triggers on participant-object attachments.

    Args:
        simulation: Test owner.
    """

    def task(data: Any) -> Generator[None, None, None]:
        yield

    participant = PythonParticipant(task)
    with pytest.raises(StatusError) as misplaced:
        simulation.attach_participant("task", participant, position=1, trigger_producers=["missing"])
    assert misplaced.value.code == StatusCode.INVALID_ARGUMENT
    simulation.attach_participant("task", participant, position=1, reactive=True, trigger_producers=["missing"])
    with pytest.raises(StatusError) as unknown:
        simulation.step(1)
    assert unknown.value.code == StatusCode.NOT_FOUND


def test_reactive_view_participant_subclass_uses_trigger_time(simulation: Any) -> None:
    """Drive an IViewParticipant subclass reactively, without a requested cadence.

    Args:
        simulation: Test owner.
    """
    from isaacsim.simulation import IViewParticipant

    seen = []
    closed = []

    def produce(data: Any) -> Generator[None, None, None]:
        yield
        data.write("/Output", "event", [7])
        yield

    class Consumer(IViewParticipant):
        def initialize(self, data: Any) -> None:
            self.data = data

        def get_next_activation_time(self) -> int:
            raise AssertionError("Reactive participants must not be asked for a fixed-rate activation")

        def execute(self, activation: Any) -> bool:
            value = int(self.data.read("/Output", "event").numpy()[0]) if activation.time else None
            seen.append((activation.time, activation.elapsed, value))
            return False

        def close(self) -> None:
            self.data = None
            closed.append(True)

    simulation.attach_participant("producer", PythonParticipant(produce, rate=RationalRate(100_000_000)), position=1)
    simulation.attach_participant("consumer", Consumer(), position=2, reactive=True, trigger_producers=["producer"])
    simulation.step(25)
    assert seen == [(0, 0, None), (10, 10, 7)]
    simulation.close()
    assert closed == [True]


@pytest.mark.parametrize("failure_phase", [None, "initialize", "execute"])
def test_worker_thread_state_lifetime(simulation: Any, failure_phase: str | None) -> None:
    """Keep worker-local state through callbacks and release it before owner cleanup.

    Args:
        simulation: Test owner.
        failure_phase: Callback that fails, or None for ordinary shutdown.
    """
    import threading
    import weakref

    from isaacsim.simulation import IViewParticipant

    local = threading.local()
    owner_thread = threading.get_ident()
    owner_marker = object()
    local.marker = owner_marker
    events = []
    retained = []

    class Token:
        pass

    class Participant(IViewParticipant):
        def __init__(self) -> None:
            super().__init__()
            self.time = 0

        def initialize(self, view: Any) -> None:
            local.marker = object()
            local.token = Token()
            retained.append(weakref.ref(local.token))
            weakref.finalize(local.token, lambda: events.append(("finalize", threading.get_ident())))
            self.marker = local.marker
            self.check("initialize")
            if failure_phase == "initialize":
                raise ValueError("thread-state initialize failure")

        def check(self, phase: str) -> None:
            assert threading.get_ident() != owner_thread
            assert local.marker is self.marker
            assert local.token is retained[0]()
            events.append((phase, threading.get_ident()))

        def get_next_activation_time(self) -> int:
            self.check("next")
            return self.time

        def execute(self, activation: Any) -> bool:
            self.check("execute")
            self.time += 10
            if failure_phase == "execute":
                raise ValueError("thread-state execute failure")
            return False

        def on_published(self) -> None:
            self.check("published")

        def on_stopped(self) -> None:
            self.check("stopped")

        def close(self) -> None:
            assert threading.get_ident() == owner_thread
            assert local.marker is owner_marker
            assert retained[0]() is None
            events.append(("close", threading.get_ident()))

    participant = Participant()
    simulation.attach_participant("thread_state", participant, position=1)
    if failure_phase:
        with pytest.raises(Exception, match=f"thread-state {failure_phase} failure"):
            simulation.step(21)
    else:
        simulation.step(21)
    simulation.close()

    phases = [phase for phase, _ in events]
    assert phases[0] == "initialize"
    assert phases[-2:] == ["finalize", "close"]
    assert len({thread for _, thread in events[:-1]}) == 1
    if failure_phase != "initialize":
        assert "next" in phases and "execute" in phases
        assert phases[-3] == "stopped"
    if not failure_phase:
        assert phases.count("execute") == 3
        assert "published" in phases


def test_pause_and_run_until_race_participants_at_several_rates(simulation: Any) -> None:
    """Pause, pull in and extend the run target while participants at several rates are admitted past it.

    Every command races the scheduler: the run must pause where it says, never fail, and every waiting
    ``step_to`` must complete.

    Args:
        simulation: Test owner.
    """

    def task(data: Any) -> Generator[None, None, None]:
        while True:
            yield

    for index, rate in enumerate([60, 100, 37, 240]):
        simulation.attach_participant(
            f"participant{index}", PythonParticipant(task, rate=RationalRate(rate, 1)), position=index + 1
        )

    def wait_while_running() -> None:
        deadline = time.monotonic() + 10.0
        while simulation.state == SimulationState.RUNNING and time.monotonic() < deadline:
            time.sleep(0.0005)

    choices = random.Random(7)
    waiters: list[tuple[threading.Thread, list[BaseException | None]]] = []
    for _ in range(120):
        start = choices.randrange(3)
        if start == 0:
            simulation.play()
        elif start == 1:
            simulation.run_until(simulation.current_time + choices.randrange(1, 50_000_000))
        else:
            outcome: list[BaseException | None] = []
            target = simulation.current_time + choices.randrange(1, 80_000_000)

            def step(target: int = target, outcome: list[BaseException | None] = outcome) -> None:
                try:
                    simulation.step_to(target)
                    outcome.append(None)
                except StatusError as error:
                    outcome.append(error)

            stepper = threading.Thread(target=step)
            stepper.start()
            time.sleep(0.001)
            waiters.append((stepper, outcome))
        time.sleep(choices.random() * 0.01)
        action = choices.randrange(4)
        if action == 0:
            simulation.pause()
        elif action == 1:
            # A target behind the run is refused once the run has paused, which it may have done already.
            with contextlib.suppress(StatusError):
                simulation.run_until(0)
        elif action == 2:
            with contextlib.suppress(StatusError):
                simulation.run_until(simulation.current_time + choices.randrange(0, 3_000_000))
        else:
            simulation.run_until(None)
            time.sleep(0.002)
            simulation.pause()
        wait_while_running()
        assert simulation.state == SimulationState.PAUSED, simulation.inspect_timing().failure
    for stepper, outcome in waiters:
        stepper.join(timeout=10.0)
        assert not stepper.is_alive()
        assert outcome == [None]
    assert simulation.inspect_timing().failure is None


def run_fresh_interpreter(body: str, *arguments: str, environment: dict[str, str] | None = None) -> str:
    """Run a script in a new interpreter, where Warp is not yet initialized, and return its standard output.

    Args:
        body: Script source. It can read Warp's runtime state through ``warp_context``.
        *arguments: Command-line arguments the script reads from ``sys.argv[1:]``.
        environment: Variables to set in the child's environment.

    Returns:
        Standard output of the script.
    """
    header = textwrap.dedent("""
        import sys
        try:
            import warp._src.context as warp_context
            warp_context.runtime
        except (ImportError, AttributeError):
            print("unsupported-warp", flush=True)
            sys.exit(0)
        assert warp_context.runtime is None, "Warp was initialized when the script started"
        """)
    result = subprocess.run(
        [sys.executable, "-c", header + textwrap.dedent(body), *arguments],
        capture_output=True,
        text=True,
        timeout=120,
        env={**os.environ, **(environment or {})},
    )
    assert result.returncode == 0, result.stderr
    if "unsupported-warp" in result.stdout.splitlines():
        pytest.skip("This Warp version does not expose its runtime state at warp._src.context.runtime")
    return result.stdout


def test_constructing_a_participant_initializes_warp_before_the_first_activation() -> None:
    """Warp's one-time runtime initialization runs at construction, outside the activation timeout.

    Each process initializes Warp's native runtime once, on its first Array conversion or Warp call, which a task
    usually makes in its first activation. On a cold machine that initialization can outlast the activation timeout.
    """
    output = run_fresh_interpreter(
        """
        import warp as wp
        from isaacsim.context.usd import Backend, make_usd_context
        from isaacsim.simulation import PythonParticipant, make_simulation

        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(sys.argv[1])

        def task(view):
            wp.zeros(1, dtype=wp.float32, device="cpu")
            yield

        with make_simulation(stage.stage_id) as simulation:
            simulation.create()
            assert warp_context.runtime is None, "Warp was initialized before the participant was constructed"
            participant = PythonParticipant(task)
            assert warp_context.runtime is not None, "Constructing the participant did not initialize Warp"
            simulation.attach_participant("control", participant, position=1)
            simulation.step(1)
        stage.close()
        print("completed", flush=True)
        """,
        SIMULATION_STAGE_HEADER,
    )
    assert "completed" in output.splitlines()


def test_a_participant_that_does_not_use_warp_runs_when_warp_cannot_initialize(tmp_path: pathlib.Path) -> None:
    """A Warp initialization failure at construction leaves Warp for the task's first use, as before construction did.

    Args:
        tmp_path: Directory for a file under which Warp's kernel cache cannot be created.
    """
    blocker = tmp_path / "file"
    blocker.write_text("")
    output = run_fresh_interpreter(
        """
        from isaacsim.common.interfaces import ParticipantActivation
        from isaacsim.simulation import PythonParticipant

        def task(view):
            yield "ran"

        participant = PythonParticipant(task)
        assert warp_context.runtime is None, "Warp initialized although its kernel cache cannot be created"
        participant.initialize(object())
        assert participant.execute(ParticipantActivation(0))
        print(participant.value, flush=True)
        participant.close()
        """,
        environment={"WARP_CACHE_PATH": str(blocker / "cache")},
    )
    assert "ran" in output.splitlines()


def test_unit_rejects_a_non_callable_task() -> None:
    """The factory must be callable."""
    with pytest.raises(TypeError, match="generator factory"):
        PythonParticipant(42)  # type: ignore[arg-type]


def test_unit_lifecycle_errors() -> None:
    """Initialize only once, and execute only between initialize and close."""
    participant = PythonParticipant(lambda view: iter(()))
    activation = ParticipantActivation(0)
    with pytest.raises(RuntimeError, match="not open"):
        participant.execute(activation)
    participant.initialize(object())  # type: ignore[arg-type]
    with pytest.raises(RuntimeError, match="only once"):
        participant.initialize(object())  # type: ignore[arg-type]
    participant.close()
    with pytest.raises(RuntimeError, match="not open"):
        participant.execute(activation)
    with pytest.raises(RuntimeError, match="only once"):
        participant.initialize(object())  # type: ignore[arg-type]


def test_unit_task_must_return_a_generator() -> None:
    """A factory that returns a non-generator fails the first execution."""
    participant = PythonParticipant(lambda view: [1, 2])  # type: ignore[arg-type, return-value]
    participant.initialize(object())  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="generator"):
        participant.execute(ParticipantActivation(0))
    participant.close()


def test_unit_yields_completion_and_activation() -> None:
    """Each execution advances the generator once; completion stops advancing it."""
    advanced: list[int] = []
    views: list[object] = []

    def task(view: object) -> Generator[int, None, str]:
        views.append(view)
        for index in range(2):
            advanced.append(index)
            yield index
        return "finished"

    view = object()
    participant = PythonParticipant(task, rate=RationalRate(100))  # type: ignore[arg-type]
    assert participant.activation is None and participant.value is None and participant.result is None
    participant.initialize(view)  # type: ignore[arg-type]
    assert not advanced  # Application code starts at the first activation.
    for index in range(2):
        activation = ParticipantActivation(index * 10_000_000, elapsed=index)
        assert participant.execute(activation)
        assert participant.value == index and not participant.done
        assert participant.activation.time == activation.time
    assert views == [view]
    final = ParticipantActivation(20_000_000)
    assert participant.execute(final)
    assert participant.done and participant.value is None and participant.result == "finished"
    after = ParticipantActivation(30_000_000)
    assert not participant.execute(after)
    assert participant.activation.time == 30_000_000
    assert advanced == [0, 1]
    assert participant.result == "finished"
    participant.close()


def test_unit_close_unwinds_the_generator_and_is_idempotent() -> None:
    """Closing runs the generator's cleanup once, even when called repeatedly."""
    cleanup: list[bool] = []

    def task(view: object) -> Generator[None, None, None]:
        try:
            while True:
                yield
        finally:
            cleanup.append(True)

    participant = PythonParticipant(task)  # type: ignore[arg-type]
    participant.initialize(object())  # type: ignore[arg-type]
    assert participant.execute(ParticipantActivation(0))
    assert not cleanup
    participant.close()
    assert cleanup == [True]
    participant.close()
    assert cleanup == [True]
