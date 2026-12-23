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

"""Test Python-implemented native participants scheduled through the local host."""

from __future__ import annotations

import gc
import os
import subprocess
import sys
import textwrap
import threading
import warnings
import weakref
from collections.abc import Callable, Iterator

import isaacsim.simulation as runtime
import pytest
from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.simulation import RationalRate

_STAGES: list[UsdContext] = []


def new_stage() -> int:
    """Create an in-memory OVStage stage with an /Output prim.

    Returns:
        Open stage identifier.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/Output", "Xform")
    _STAGES.append(stage)
    return stage.stage_id


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _STAGES:
        _STAGES.pop().close()


MS = 1_000_000


class Engine(runtime.IViewParticipant):
    """Fixed-period participant recording its activations and lifecycle calls.

    Args:
        period: Activation period in nanoseconds.
        publish: Predicate selecting activations that publish output.
    """

    def __init__(self, period: int = 10 * MS, publish: Callable[[int], bool] = lambda time: True) -> None:
        super().__init__()
        self.period = period
        self.publish = publish
        self.next_time = 0
        self.activations: list[tuple[int, int]] = []
        self.calls: list[str] = []
        self.fail_at: int | None = None
        self.error: Exception | None = None
        self.result: object = None
        self.initialize_error: Exception | None = None
        self.next_result: object = None
        self.close_failures = 0
        self.data: ISimulationView | None = None

    def initialize(self, data: ISimulationView) -> None:
        """Record initialization and retain the participant data context.

        Args:
            data: Activation-scoped simulation data.
        """
        self.calls.append("initialize")
        self.data = data
        if self.initialize_error is not None:
            raise self.initialize_error

    def get_next_activation_time(self) -> int:
        """Get the configured activation time or injected invalid result.

        Returns:
            Next activation time in nanoseconds.
        """
        if self.next_result is not None:
            return self.next_result  # type: ignore[return-value]
        return self.next_time

    def execute(self, activation: runtime.ParticipantActivation) -> bool:
        """Record an activation and publish output unless disabled.

        Args:
            activation: Current activation timing.

        Returns:
            Whether this activation publishes output.
        """
        self.activations.append((activation.time, activation.elapsed))
        if activation.time == self.fail_at:
            if self.error is not None:
                raise self.error
            return self.result  # type: ignore[return-value]
        self.next_time = activation.time + self.period
        if not self.publish(activation.time):
            return False
        # Writing is what publishes output to reactive consumers.
        self.data.write("/Output", "value", [float(activation.time)])
        return True

    def close(self) -> None:
        """Record cleanup and raise an injected failure when configured."""
        self.calls.append("close")
        if self.close_failures:
            self.close_failures -= 1
            raise runtime.StatusError("detach failed", runtime.StatusCode.DATA_LOSS)


def run_script(body: str) -> list[str]:
    """Run a script in a fresh interpreter, failing on crash or hang.

    Args:
        body: Script appended to the common setup.

    Returns:
        Whitespace-separated stdout words.
    """
    header = textwrap.dedent("""
        import gc
        import threading
        import isaacsim.simulation as runtime
        from isaacsim.simulation import RationalRate
        from isaacsim.context.usd import Backend, UsdContext, make_usd_context

        STAGES = []

        def new_stage():
            stage = make_usd_context(Backend.OVSTAGE)
            stage.create()
            STAGES.append(stage)
            return stage.stage_id

        class Engine(runtime.IViewParticipant):
            def __init__(self):
                super().__init__()
                self.next_time = 0
                self.started = threading.Event()
                self.simulation = None
            def initialize(self, data):
                pass
            def get_next_activation_time(self):
                return self.next_time
            def execute(self, activation):
                self.next_time = activation.time + 1_000_000
                self.started.set()
                return False
            def close(self):
                print("closed", flush=True)
        """)
    result = subprocess.run(
        [sys.executable, "-c", header + textwrap.dedent(body)],
        capture_output=True,
        text=True,
        timeout=60,
        env=os.environ.copy(),
    )
    if result.returncode != 0:
        pytest.fail(f"exit code {result.returncode}: {result.stderr}")
    # Native libraries may log bracketed startup lines to stdout; keep only the script's own output.
    lines = [line for line in result.stdout.splitlines() if not line.startswith("[")]
    return " ".join(lines).split()


def start_engine(engine: runtime.IViewParticipant) -> runtime.Simulation:
    """Create a simulation and attach the supplied engine.

    Args:
        engine: IParticipant to attach.

    Returns:
        Configured simulation ready to run.
    """
    simulation = runtime.make_simulation(new_stage())
    simulation.create()
    simulation.attach_participant("engine", engine, position=1)
    return simulation


def test_participant_drives_reactive_view() -> None:
    """Verify a Python participant's publications trigger a reactive view and lifecycle calls run once."""
    engine = Engine(publish=lambda time: time in (10 * MS, 30 * MS))
    observed: list[int] = []
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("engine", engine, position=1)
        simulation.attach_participant("observer", reactive=True, position=2, trigger_producers=["engine"])
        view = simulation.bind_view(runtime.SimulationViewContext("observer"))

        def observe() -> None:
            while view.step():
                observed.append(view.current_time)

        worker = threading.Thread(target=observe)
        worker.start()
        try:
            simulation.step(40 * MS)
        finally:
            simulation.stop()
            worker.join()
    assert engine.activations == [(0, 0)] + [(time * MS, 10 * MS) for time in (10, 20, 30, 40)]
    assert observed == [0, 10 * MS, 30 * MS]
    assert engine.calls == ["initialize", "close"]


@pytest.mark.parametrize(
    ("error", "result", "code"),
    [
        (runtime.StatusError("unsupported", runtime.StatusCode.NOT_SUPPORTED), None, "NOT_SUPPORTED"),
        (ValueError("bad value"), None, "INTERNAL_ERROR"),
        (None, "yes", "INVALID_ARGUMENT"),
    ],
    ids=["status_error", "python_exception", "wrong_result_type"],
)
def test_python_errors_map_to_status(error: Exception | None, result: object, code: str) -> None:
    """Verify participant errors map to status failures.

    Args:
        error: Injected exception, if any.
        result: Injected execute return value.
        code: Expected status code name.
    """
    engine = Engine()
    engine.fail_at = 10 * MS
    engine.error = error
    engine.result = result
    simulation = runtime.make_simulation(new_stage())
    simulation.create()
    simulation.attach_participant("engine", engine, position=1)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.step(20 * MS)
    assert raised.value.code == getattr(runtime.StatusCode, code)
    if error is not None:
        assert str(error) in str(raised.value)
    else:
        assert str(raised.value) == "Participant.execute returned the wrong type"
    simulation.close()
    assert engine.calls == ["initialize", "close"]


def test_missing_method_fails_the_run() -> None:
    """Verify a participant without get_next_activation_time fails the run with an internal error."""

    class Incomplete(runtime.IViewParticipant):
        def initialize(self, data: ISimulationView) -> None:
            pass

        def close(self) -> None:
            pass

    simulation = runtime.make_simulation(new_stage())
    simulation.create()
    simulation.attach_participant("engine", Incomplete(), position=1)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.step(10 * MS)
    assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR
    assert "get_next_activation_time" in str(raised.value)
    simulation.close()


def test_exit_raises_close_failure_and_retries() -> None:
    """Verify leaving the context raises a close failure and a later close retries it."""
    engine = Engine()
    engine.close_failures = 1
    with pytest.raises(runtime.StatusError) as raised:
        with runtime.make_simulation(new_stage()) as simulation:
            simulation.create()
            simulation.attach_participant("engine", engine, position=1)
            simulation.step(10 * MS)
    assert raised.value.code == runtime.StatusCode.DATA_LOSS
    simulation.close()
    assert engine.calls == ["initialize", "close", "close"]


def test_exit_warns_instead_of_hiding_body_exception() -> None:
    """Verify a close failure during exit is a warning when the context body already raised."""
    engine = Engine()
    engine.close_failures = 1
    with pytest.warns(RuntimeWarning, match="detach failed"):
        with pytest.raises(KeyError, match="body"):
            with runtime.make_simulation(new_stage()) as simulation:
                simulation.create()
                simulation.attach_participant("engine", engine, position=1)
                simulation.step(10 * MS)
                raise KeyError("body")


def test_exit_reports_close_failure_as_unraisable_when_warnings_are_errors(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify a close failure the warning machinery rejects goes to the unraisable hook, not over the body error."""
    reports: list[sys.UnraisableHookArgs] = []
    monkeypatch.setattr(sys, "unraisablehook", reports.append)
    engine = Engine()
    engine.close_failures = 1
    with warnings.catch_warnings():
        warnings.simplefilter("error", RuntimeWarning)
        with pytest.raises(KeyError, match="body"):
            with runtime.make_simulation(new_stage()) as simulation:
                simulation.create()
                simulation.attach_participant("engine", engine, position=1)
                simulation.step(10 * MS)
                raise KeyError("body")
    close_reports = [report for report in reports if report.exc_type is RuntimeWarning]
    assert len(close_reports) == 1
    assert "detach failed" in str(close_reports[0].exc_value)
    # The failed close can be retried.
    simulation.close()
    assert engine.calls == ["initialize", "close", "close"]


def test_exit_hook_warns_when_a_simulation_fails_to_close() -> None:
    """Verify the interpreter-exit hook warns about a failed close and a retry then succeeds."""
    engine = Engine()
    engine.close_failures = 1
    simulation = start_engine(engine)
    simulation.step(10 * MS)
    with pytest.warns(RuntimeWarning, match="Simulation close at exit failed"):
        runtime.impl._close_live_simulations()
    simulation.close()
    assert engine.calls == ["initialize", "close", "close"]


def test_attach_rejects_participant_from_view_identity() -> None:
    """Verify a view cannot be bound to the identity of an attached participant object."""
    simulation = runtime.make_simulation(new_stage())
    simulation.create()
    simulation.attach_participant("engine", Engine(), position=1)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.bind_view(runtime.SimulationViewContext("engine", rate=RationalRate(60)))
    assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
    simulation.close()


def test_releasing_running_simulation_does_not_deadlock() -> None:
    """Verify dropping the last reference to a running simulation closes it without deadlocking."""
    # A Python participant worker needs the GIL; dropping the last reference must not join it while holding it.
    output = run_script("""
        engine = Engine()
        simulation = runtime.make_simulation(new_stage())
        simulation.create()
        simulation.attach_participant("engine", engine, position=1)
        simulation.play()
        assert engine.started.wait(10)
        del simulation
        gc.collect()
        print("released", flush=True)
        """)
    assert output == ["closed", "released"]


def test_release_on_participant_worker_closes_without_crashing() -> None:
    """Verify teardown triggered from the participant's own worker thread closes cleanly."""
    # The participant drops the only reference, so teardown runs on its own worker thread.
    output = run_script("""
        closed = threading.Event()
        class Releasing(Engine):
            def execute(self, activation):
                result = super().execute(activation)
                if activation.time == 2_000_000:
                    self.simulation = None
                return result
            def close(self):
                super().close()
                closed.set()
        engine = Releasing()
        engine.simulation = runtime.make_simulation(new_stage())
        engine.simulation.create()
        engine.simulation.attach_participant("engine", engine, position=1)
        engine.simulation.play()
        assert closed.wait(10)
        print("done", flush=True)
        """)
    assert output == ["closed", "done"]


def test_exit_without_close_closes_running_simulation() -> None:
    """Verify interpreter exit closes a running simulation that was never closed explicitly."""
    output = run_script("""
        engine = Engine()
        simulation = runtime.make_simulation(new_stage())
        simulation.create()
        simulation.attach_participant("engine", engine, position=1)
        simulation.play()
        assert engine.started.wait(10)
        print("exiting", flush=True)
        """)
    assert output == ["exiting", "closed"]


def test_exit_wakes_application_view_threads() -> None:
    """Verify interpreter exit wakes application threads blocked in a view step."""
    # Without closing before non-daemon threads are joined, this view thread would block exit forever.
    output = run_script("""
        stepped = threading.Event()
        simulation = runtime.make_simulation(new_stage())
        simulation.create()
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(60)))
        def run():
            while view.step():
                stepped.set()
            print("view-stopped", flush=True)
        threading.Thread(target=run).start()
        simulation.play()
        assert stepped.wait(10)
        print("exiting", flush=True)
        """)
    assert output == ["exiting", "view-stopped"]


def test_live_simulations_lists_open_simulations_in_creation_order() -> None:
    """Verify the exit list holds every simulation still alive, in creation order, without collected ones."""
    from isaacsim.simulation.bindings._bindings import live_simulations

    first = runtime.make_simulation(new_stage())
    collected = runtime.make_simulation(new_stage())
    third = runtime.make_simulation(new_stage())
    collected_ref = weakref.ref(collected)
    del collected
    gc.collect()
    assert collected_ref() is None
    # Making another simulation prunes the collected one from the list.
    fourth = runtime.make_simulation(new_stage())
    expected = [first, third, fourth]
    listed = [live for live in live_simulations() if any(live is simulation for simulation in expected)]
    assert [id(live) for live in listed] == [id(simulation) for simulation in expected]
    for simulation in expected:
        simulation.close()


def test_exit_closes_simulation_without_a_python_name() -> None:
    """Verify interpreter exit closes a simulation that no Python name refers to but an endpoint binder keeps."""
    # If exit skipped it, the view thread would block forever. The collected simulation is pruned from the list first.
    output = run_script("""
        stepped = threading.Event()
        dropped = runtime.make_simulation(new_stage())
        del dropped
        gc.collect()
        simulation = runtime.make_simulation(new_stage())
        simulation.create()
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(60)))
        def run():
            while view.step():
                stepped.set()
            print("view-stopped", flush=True)
        threading.Thread(target=run).start()
        simulation.play()
        assert stepped.wait(10)
        binder = simulation.endpoint_binder(None)
        del simulation
        print("exiting", flush=True)
        """)
    assert output == ["exiting", "view-stopped"]


def _initialize_failure() -> Engine:
    """Create an engine whose initialize raises.

    Returns:
        Engine configured to fail initialization.
    """
    engine = Engine()
    engine.initialize_error = RuntimeError("no device")
    return engine


def _wrong_time() -> Engine:
    """Create an engine whose next activation time has the wrong type.

    Returns:
        Engine configured to return an invalid time.
    """
    engine = Engine()
    engine.next_result = "soon"
    return engine


@pytest.mark.parametrize(
    ("factory", "code", "message"),
    [
        (_initialize_failure, runtime.StatusCode.INTERNAL_ERROR, "RuntimeError: no device"),
        (
            _wrong_time,
            runtime.StatusCode.INVALID_ARGUMENT,
            "Participant.get_next_activation_time returned the wrong type",
        ),
    ],
    ids=["initialize_failure", "wrong_time_type"],
)
def test_initialize_and_time_failures_map_to_status(
    factory: Callable[[], Engine], code: runtime.StatusCode, message: str
) -> None:
    """Verify initialization and activation-time failures map to status errors.

    Args:
        factory: Factory for an engine with the failure.
        code: Expected status code.
        message: Expected failure message.
    """
    engine = factory()
    simulation = start_engine(engine)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.step(10 * MS)
    assert raised.value.code == code
    assert str(raised.value) == message
    simulation.close()
    assert engine.calls == ["initialize", "close"]


def test_missing_close_reports_status_without_stale_error() -> None:
    """Verify a participant without close() reports a status error rather than a stale Python error."""

    class NoClose(runtime.IViewParticipant):
        def __init__(self) -> None:
            super().__init__()
            self.next_time = 0

        def initialize(self, data: ISimulationView) -> None:
            pass

        def get_next_activation_time(self) -> int:
            return self.next_time

        def execute(self, activation: runtime.ParticipantActivation) -> bool:
            self.next_time = activation.time + 10 * MS
            return False

    with pytest.raises(runtime.StatusError) as raised:
        with runtime.make_simulation(new_stage()) as simulation:
            simulation.create()
            simulation.attach_participant("engine", NoClose(), position=1)
            simulation.step(10 * MS)
    assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR
    assert str(raised.value) == "Participant subclass does not define close()"


def test_attach_validates_participant_instances() -> None:
    """Verify attach rejects uninitialized participants and participants that are already attached."""

    class Uninitialized(runtime.IViewParticipant):
        def __init__(self) -> None:
            pass

    simulation = runtime.make_simulation(new_stage())
    simulation.create()
    with pytest.raises(TypeError):
        simulation.attach_participant("engine", Uninitialized(), position=1)
    engine = Engine()
    simulation.attach_participant("engine", engine, position=1)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.attach_participant("again", engine, position=2)
    assert raised.value.code == runtime.StatusCode.ALREADY_EXISTS
    simulation.close()


def test_close_releases_participant_that_references_simulation() -> None:
    """Verify closing a simulation breaks the reference cycle with a participant that holds it."""
    engine = Engine()
    simulation = start_engine(engine)
    engine.simulation = simulation  # type: ignore[attr-defined]
    simulation.step(10 * MS)
    simulation.close()
    released = weakref.ref(engine)
    del engine, simulation
    gc.collect()
    assert released() is None


def test_failures_keep_participant_and_traceback_details() -> None:
    """Verify participant failures carry the participant name, traceback, and tagged status details."""
    engine = Engine()
    engine.fail_at = 10 * MS
    engine.error = ValueError("bad value")
    simulation = start_engine(engine)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.step(20 * MS)
    assert raised.value.details["participant"] == "engine"
    assert "ValueError: bad value" in raised.value.details["traceback"]
    assert "in execute" in raised.value.details["traceback"]
    simulation.close()

    tagged = Engine()
    tagged.fail_at = 10 * MS
    tagged.error = runtime.StatusError(
        "device lost",
        runtime.StatusCode.DATA_LOSS,
        {"device": "gpu0", "retries": 3, "fatal": True, "ratio": 0.5, "participant": "spoofed"},
    )
    simulation = start_engine(tagged)
    with pytest.raises(runtime.StatusError) as raised:
        simulation.step(20 * MS)
    assert raised.value.code == runtime.StatusCode.DATA_LOSS
    details = raised.value.details
    assert details == {"device": "gpu0", "retries": 3, "fatal": True, "ratio": 0.5, "participant": "engine"}
    assert details["fatal"] is True
    assert isinstance(details["ratio"], float)
    simulation.close()


def test_reentrant_close_from_participant_close_is_rejected() -> None:
    """Verify closing the simulation from inside participant close() is rejected without hanging."""
    # In a subprocess, so a regression fails on timeout instead of hanging the test runner.
    output = run_script("""
        class Reentrant(Engine):
            def close(self):
                super().close()
                try:
                    self.simulation.close()
                except runtime.StatusError as error:
                    print(error.code.name, flush=True)

        engine = Reentrant()
        engine.simulation = runtime.make_simulation(new_stage())
        engine.simulation.create()
        engine.simulation.attach_participant("engine", engine, position=1)
        engine.simulation.step(10_000_000)
        engine.simulation.close()
        print("returned", flush=True)
        """)
    assert output == ["closed", "PRECONDITION_FAILED", "returned"]


def test_close_before_first_run_releases_participant_cycle() -> None:
    """Verify closing a never-run simulation releases a participant that references it."""
    engine = Engine()
    simulation = start_engine(engine)
    engine.simulation = simulation  # type: ignore[attr-defined]
    simulation.close()
    released = weakref.ref(engine)
    del engine, simulation
    gc.collect()
    assert released() is None


def test_execute_can_be_called_directly() -> None:
    """Verify a participant's execute can be called directly with a constructed activation."""
    # Without initialize() there is no view, so the engine runs without publishing.
    engine = Engine(publish=lambda time: False)
    activation = runtime.ParticipantActivation(10 * MS, elapsed=10 * MS)
    assert (activation.time, activation.elapsed) == (10 * MS, 10 * MS)
    assert not engine.execute(activation)
    assert engine.next_time == 20 * MS


def test_failed_view_participant_close_does_not_retain_endpoint_cycle() -> None:
    """A failed close cannot keep the view, endpoint and generator alive after owner destruction."""
    from isaacsim.simulation import PythonParticipant

    def task(view):
        while True:
            yield

    class FailedClose(PythonParticipant):
        def close(self):
            raise RuntimeError("resource close failed")

    participant = FailedClose(task)
    reference = weakref.ref(participant)
    simulation = runtime.make_simulation(new_stage())
    simulation.create()
    simulation.attach_participant("failed_close", participant, position=1)
    simulation.step(1)
    with pytest.raises(runtime.StatusError, match="resource close failed"):
        simulation.close()
    del participant, simulation
    gc.collect()
    assert reference() is None


def test_reentrant_close_from_worker_local_finalizer_is_rejected() -> None:
    """Worker identity remains registered until Python thread-local finalizers finish."""
    output = run_script("""
        local = threading.local()
        class Token:
            def __del__(self):
                try:
                    engine.simulation.close()
                except runtime.StatusError as error:
                    print(error.code.name, flush=True)
        class Reentrant(Engine):
            def initialize(self, data):
                local.token = Token()
        engine = Reentrant()
        engine.simulation = runtime.make_simulation(new_stage())
        engine.simulation.create()
        engine.simulation.attach_participant("engine", engine, position=1)
        engine.simulation.step(1)
        engine.simulation.close()
        print("returned", flush=True)
        """)
    assert output == ["PRECONDITION_FAILED", "closed", "returned"]


def test_pending_teardown_waits_for_close_thread_local_cleanup() -> None:
    """Detached participant cleanup must finish its Python finalizers before reporting completion."""
    output = run_script("""
        from isaacsim.simulation.bindings._bindings import wait_for_pending_teardowns
        local = threading.local()
        entered = threading.Event()
        release = threading.Event()
        finalized = threading.Event()
        returned = threading.Event()
        class Token:
            def __del__(self):
                entered.set()
                if release.wait(10):
                    finalized.set()
        class Releasing(Engine):
            def execute(self, activation):
                result = super().execute(activation)
                if activation.time == 2_000_000:
                    self.simulation = None
                return result
            def close(self):
                local.token = Token()
                super().close()
        engine = Releasing()
        engine.simulation = runtime.make_simulation(new_stage())
        engine.simulation.create()
        engine.simulation.attach_participant("engine", engine, position=1)
        engine.simulation.play()
        assert entered.wait(10)
        def wait():
            wait_for_pending_teardowns()
            returned.set()
        waiter = threading.Thread(target=wait)
        waiter.start()
        try:
            assert not returned.wait(0.1), "teardown reported completion before Python cleanup"
        finally:
            release.set()
            waiter.join(10)
        assert not waiter.is_alive() and returned.is_set() and finalized.is_set()
        print("cleaned", flush=True)
        """)
    assert output == ["closed", "cleaned"]
