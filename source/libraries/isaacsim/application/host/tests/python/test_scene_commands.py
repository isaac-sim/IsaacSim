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

"""Scene commands on a real and a fake simulation: write timing, ordering, batching, receipts, and capture lifecycle."""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from types import SimpleNamespace
from typing import Any

import isaacsim.context.usd  # noqa: F401 - a declared dependency; a broken install fails the suite
import numpy as np
import pytest
from isaacsim.application.host import SceneCommands
from isaacsim.application.host.impl.scene_commands import CommandRejectedError
from isaacsim.application.host.impl.transport import ReloadingError, ServiceError
from isaacsim.application.host.impl.world import World
from isaacsim.simulation import Period, RationalRate
from isaacsim_test import SIMULATION_STAGE_HEADER

STAGE = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def Xform "A"
    {
        custom double value = 0
        custom double other = 0
    }
    def Xform "B"
    {
        custom double value = 0
    }
}
"""

RATE = RationalRate(60)
PERIOD = Period(RATE)


def write(path: str, value: float) -> Callable[[Any], None]:
    """Provide write behavior for the test.

    Args:
        path: Absolute prim or resource path.
        value: Value to validate and apply.

    Returns:
        Value supplied by the test fixture.
    """
    return lambda view: view.write([path], "value", np.array([value]))


@pytest.fixture
def world() -> Iterator[World]:
    """Provide world behavior for the test.

    Yields:
        The initialized test resource, released after the test.
    """
    opened = World.open(STAGE, scene="test", rate=RATE)
    yield opened
    opened.close()


def read(world: World, path: str) -> float:
    """Provide read behavior for the test.

    Args:
        world: Open simulation world owning the stage and participants.
        path: Absolute prim or resource path.

    Returns:
        Value supplied by the test fixture.
    """
    return float(np.asarray(world.published.read([path], "value").numpy())[0])


@pytest.fixture
def commands() -> Iterator[SceneCommands]:
    """Provide an unattached command queue, closed afterwards.

    Yields:
        The queue under test.
    """
    queue = SceneCommands(rate=RationalRate(60))
    yield queue
    queue.close()


def fake_view(time_ns: int = 100) -> SimpleNamespace:
    """Build the minimal simulation view an activation reads.

    Args:
        time_ns: Current simulation time.

    Returns:
        View namespace.
    """
    return SimpleNamespace(current_time=time_ns)


def activate(queue: SceneCommands, activation: int = 1, time_ns: int = 100) -> None:
    """Run one activation and publish its receipts as the scheduler would.

    Args:
        queue: Queue under test.
        activation: Sequential activation number.
        time_ns: Current simulation time.
    """
    queue._capture_activation(fake_view(time_ns), activation)
    queue._published()


def test_rejected_execution_precondition_does_not_fail_world(world: World) -> None:
    """A Play/edit race is a refusal, not a partially executed scene command.

    Args:
        world: Current simulation world.
    """

    def reject(view: Any) -> None:
        """Provide reject for the test.

        Args:
            view: Simulation view or viewport being inspected.
        """
        raise ValueError("Simulation is playing")

    rejected = world.commands.submit_command("edit", "edit", ("value",), write("/World/A", 9.0), validate=reject)
    world.step_frame()
    with pytest.raises(ValueError, match="playing"):
        rejected.result(timeout=1)
    assert read(world, "/World/A") == 0
    assert world.commands.failure is None
    accepted = world.commands.submit("/World/A", "value", write("/World/A", 3.0))
    world.step_frame()
    accepted.result(timeout=1)
    assert read(world, "/World/A") == 3


@pytest.mark.parametrize(
    "error",
    [ValueError("Camera was unbound"), ServiceError(412, "PRECONDITION_FAILED", "Camera was unbound")],
    ids=["value", "service"],
)
def test_apply_refusal_preserves_error_and_continues_publication(world: World, error: Exception) -> None:
    """A late refusal keeps its error and permits independent and subsequent native writes."""
    validated: list[bool] = []

    def refuse(view: Any) -> None:
        assert validated == [True]
        raise CommandRejectedError(error) from error

    rejected = world.commands.submit_command(
        "camera", "camera", ("value",), refuse, validate=lambda view: validated.append(True)
    )
    independent = world.commands.submit_command(
        "other", "other", ("other",), lambda view: view.write(["/World/A"], "other", np.array([7.0]))
    )
    world.step_frame()
    with pytest.raises(type(error)) as refused:
        rejected.result(timeout=1)
    assert refused.value is error
    if isinstance(error, ServiceError):
        assert (refused.value.status, refused.value.code) == (412, "PRECONDITION_FAILED")
    assert independent.result(timeout=1) == 0
    assert float(world.published.read(["/World/A"], "other").numpy()[0]) == 7
    assert read(world, "/World/A") == 0
    assert world.commands.ledger.status("camera") == {"state": "failed", "error": f"{type(error).__name__}: {error}"}
    assert world.commands.stats()["rejected"] == 1
    assert world.commands.stats()["applied"] == 1
    assert world.commands.failure is None
    accepted = world.commands.submit_command("later", "later", ("value",), write("/World/A", 3.0))
    world.step_frame()
    assert accepted.result(timeout=1) == PERIOD.time_at(1)
    assert read(world, "/World/A") == 3
    assert world.commands.failure is None


@pytest.mark.parametrize(
    "error",
    [ValueError("partial write"), ServiceError(412, "PRECONDITION_FAILED", "partial write")],
    ids=["value", "service"],
)
def test_unwrapped_apply_error_after_write_still_fails_world(world: World, error: Exception) -> None:
    """An ordinary exception after a native write still stops the participant."""
    from isaacsim.common.exceptions import StatusError

    def mutate_then_fail(view: Any) -> None:
        view.write(["/World/A"], "value", np.array([9.0]))
        raise error

    failed = world.commands.submit_command("camera", "camera", ("value",), mutate_then_fail)
    sibling = world.commands.submit_command(
        "other", "other", ("other",), lambda view: view.write(["/World/A"], "other", np.array([7.0]))
    )
    with pytest.raises(StatusError):
        world.step_frame()
    with pytest.raises(type(error)) as raised:
        failed.result(timeout=1)
    assert raised.value is error
    with pytest.raises(ReloadingError, match="reset required"):
        sibling.result(timeout=1)
    assert world.commands.failure == f"{type(error).__name__}: partial write"
    later = world.commands.submit("/World/A", "value", write("/World/A", 3.0))
    with pytest.raises(ReloadingError):
        later.result(timeout=1)


def test_failed_validation_refuses_without_failing_the_queue(
    commands: SceneCommands,
) -> None:
    """A refused precondition rejects only its command and leaves later work running."""
    ran: list[str] = []

    def refuse(view: Any) -> None:
        """Refuse the command."""
        raise ValueError("Simulation is playing")

    refused = commands.submit_command("r", "s", ("a",), lambda view: ran.append("r"), validate=refuse)
    accepted = commands.submit_command("ok", "s", ("b",), lambda view: ran.append("ok"))
    activate(commands)
    with pytest.raises(ValueError, match="playing"):
        refused.result(timeout=0)
    assert accepted.result(timeout=0) == 100
    assert ran == ["ok"]
    assert commands.stats()["rejected"] == 1 and commands.failure is None


def test_writes_apply_at_the_next_activation_in_order(world: World) -> None:
    """Verify writes apply at the next activation in order.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    first = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    assert world.commands.has_pending() and not first.done()
    world.step_frame()
    assert first.result(timeout=5) == 0
    assert read(world, "/World/A") == 1.0
    second = world.commands.submit("/World/A", "value", write("/World/A", 2.0))
    world.step_frame()
    assert second.result(timeout=5) == PERIOD.time_at(1)
    assert read(world, "/World/A") == 2.0 and not world.commands.has_pending()


def test_a_later_participant_sees_scene_writes_in_the_same_frame() -> None:
    """Verify a later participant sees captured writes in the same frame."""
    world = World.open(STAGE, scene="test", rate=RATE)
    import isaacsim.simulation as orchestration

    world.simulation.attach_participant("observer", position=60)
    view = world.simulation.bind_view(orchestration.SimulationViewContext("observer", rate=RationalRate(60)))
    seen: list[tuple[int, float]] = []

    def observe() -> None:
        """Provide observe for the test."""
        while view.step():
            seen.append((view.current_time, float(np.asarray(view.read(["/World/A"], "value").numpy())[0])))

    thread = threading.Thread(target=observe)
    thread.start()
    try:
        world.commands.submit("/World/A", "value", write("/World/A", 5.0))
        world.step_frame()
        world.step_frame()
    finally:
        world.simulation.stop()
        thread.join()
        world.close()
    assert seen[0] == (0, 5.0)


def test_one_write_per_column_per_activation(world: World) -> None:
    """Verify one write per column per activation.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    first = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    second = world.commands.submit("/World/B", "value", write("/World/B", 2.0))
    world.step_frame()
    assert first.result(timeout=5) == 0
    assert not second.done() and world.commands.has_pending()
    world.step_frame()
    assert (first.result(), second.result()) == (0, PERIOD.time_at(1))
    assert (read(world, "/World/A"), read(world, "/World/B")) == (1.0, 2.0)


def test_a_newer_write_of_the_same_attribute_replaces_a_queued_one(world: World) -> None:
    """Verify a newer write of the same attribute replaces a queued one.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    older = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    newer = world.commands.submit("/World/A", "value", write("/World/A", 3.0))
    world.step_frame()
    assert older.result(timeout=5) == newer.result(timeout=5) == 0
    assert read(world, "/World/A") == 3.0
    assert world.commands.stats()["applied"] == 1


def test_a_refused_write_fails_alone(world: World) -> None:
    """Verify a refused write fails alone.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    refused = world.commands.submit(
        "/World/A", "value", lambda view: view.write(["/World/A"], "value", np.array([1], np.int8))
    )
    accepted = world.commands.submit("/World/B", "other", lambda view: None)
    world.step_frame()
    with pytest.raises(Exception, match="type"):
        refused.result(timeout=5)
    assert accepted.result(timeout=5) == 0
    later = world.commands.submit("/World/A", "value", write("/World/A", 4.0))
    world.step_frame()
    assert later.result(timeout=5) == PERIOD.time_at(1) and world.commands.stats()["rejected"] == 1


def test_readers_publish_a_snapshot_per_activation(world: World) -> None:
    """Verify readers publish a snapshot per activation.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    world.commands.add_reader(
        "a", lambda view: {"value": float(np.asarray(view.read(["/World/A"], "value").numpy())[0])}
    )
    world.commands.add_reader("broken", lambda view: 1 / 0)
    world.commands.submit("/World/A", "value", write("/World/A", 7.0))
    world.step_frame()
    world.step_frame()
    snapshot = world.commands.wait_for_snapshot(1, timeout_s=5)
    assert snapshot.activation == 2 and snapshot.time_ns == PERIOD.time_at(1)
    # The second activation reads the first one's published write.
    assert snapshot.values["a"] == {"value": 7.0}
    assert snapshot.values["broken"]["error"].startswith("ZeroDivisionError")
    assert world.commands.wait_for_snapshot(2, timeout_s=0.05) is None


def test_readers_run_after_writes_and_publish_errors(commands: SceneCommands) -> None:
    """Readers observe the activation's writes and a failing reader publishes its error alone."""
    state = {"value": 0}
    commands.add_reader("value", lambda view: {"value": state["value"], "time": view.current_time})
    commands.add_reader("broken", lambda view: 1 / 0)
    commands.submit_command("w", "s", ("a",), lambda view: state.update(value=5))
    activate(commands, 3, 55)
    snapshot = commands.snapshot
    assert (snapshot.activation, snapshot.time_ns, snapshot.applied) == (3, 55, 1)
    assert snapshot.values["value"] == {"value": 5, "time": 55}
    assert snapshot.values["broken"] == {"error": "ZeroDivisionError: division by zero"}
    assert commands.wait_for_snapshot(2, timeout_s=0) is snapshot
    assert commands.wait_for_snapshot(3, timeout_s=0) is None


def test_writes_queued_after_the_simulation_stops_fail() -> None:
    """Verify writes queued after the simulation stops fail."""
    world = World.open(STAGE, scene="test", rate=RATE)
    pending = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    world.close()
    with pytest.raises(ReloadingError):
        pending.result(timeout=5)
    with pytest.raises(ReloadingError):
        world.commands.submit("/World/A", "value", write("/World/A", 1.0)).result(timeout=5)


def test_closed_commands_refuse_writes_at_once() -> None:
    """Verify a finished worker refuses writes at once."""
    world = World.open(STAGE, scene="test", rate=RATE)
    world.close()
    future = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    with pytest.raises(ReloadingError):
        future.result(timeout=0)
    world.close()
    world.close()


def test_submit_after_close_wakes_nobody() -> None:
    """A closed queue fails the receipt immediately and never signals the worker."""
    woken: list[int] = []
    queue = SceneCommands(rate=RationalRate(60), on_submit=lambda: woken.append(1))
    queue.close()
    future = queue.submit_command("c", "sig", ("a",), lambda view: None)
    with pytest.raises(ReloadingError, match="not running"):
        future.result(timeout=0)
    with pytest.raises(ReloadingError, match="not running"):
        queue.submit("/A", "value", lambda view: None).result(timeout=0)
    assert woken == [] and not queue.has_pending()


def test_close_releases_reader_adapter_while_world_is_retained(world: World) -> None:
    """Verify close releases reader adapter while world is retained.

    Args:
        world: Current simulation world.
    """
    import gc
    import weakref

    class Reader:
        """Provide Reader for the test."""

        def capture(self, view: Any) -> Any:
            """Provide capture for the test.

            Args:
                view: Simulation view or viewport being inspected.

            Returns:
                Value supplied by the test helper.
            """
            return {}

    reader = Reader()
    reference = weakref.ref(reader)
    world.commands.add_reader("adapter", reader.capture)
    world.step_frame()
    del reader
    assert reference() is not None
    world.close()
    gc.collect()
    assert reference() is None


def test_failed_publication_never_acknowledges_a_scene_command(world: World) -> None:
    """Cancel receipts on failure before close when the store refuses a staged clone during publication.

    Args:
        world: Open simulation world owning the stage and participants.
    """
    from isaacsim.common.exceptions import StatusError

    receipt = world.commands.submit_command(
        "clone", "existing target", ("usd-prim-type",), lambda view: view.clone_prim("/World/A", ["/World/B"])
    )
    with pytest.raises(StatusError):
        world.step_frame()
    with pytest.raises(ReloadingError):
        receipt.result(timeout=1)
    later = world.commands.submit("/World/A", "value", write("/World/A", 2.0))
    with pytest.raises(ReloadingError):
        later.result(timeout=0)
    world.close()


def test_another_participant_failure_cancels_queued_commands(world: World) -> None:
    """A worker exit closes its inbox even when another participant failed.

    Args:
        world: Open simulation world.
    """
    from isaacsim.common.exceptions import StatusError
    from isaacsim.simulation import PythonParticipant

    def broken(view):
        raise RuntimeError("external engine failed")
        yield

    world.simulation.attach_participant("broken", PythonParticipant(broken), position=4)
    with pytest.raises(StatusError):
        world.step_frame()
    future = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    with pytest.raises(ReloadingError):
        future.result(timeout=1)
    with pytest.raises(ReloadingError):
        world.commands.submit("/World/A", "value", write("/World/A", 2.0)).result(timeout=0)


def test_world_close_cancels_commands_when_participant_close_fails(world: World) -> None:
    """Cleanup of queued futures does not depend on successful participant resource cleanup.

    Args:
        world: Open simulation world.
    """
    from isaacsim.common.exceptions import StatusError
    from isaacsim.simulation import PythonParticipant

    class RetryClose(PythonParticipant):
        def close(self):
            if not getattr(self, "attempted", False):
                self.attempted = True
                raise RuntimeError("close failed once")
            super().close()

    def idle(view):
        while True:
            yield

    world.simulation.attach_participant("retry_close", RetryClose(idle), position=4)
    world.step_frame()
    future = world.commands.submit("/World/A", "value", write("/World/A", 1.0))
    with pytest.raises(StatusError, match="close failed once"):
        world.close()
    with pytest.raises(ReloadingError):
        future.result(timeout=0)
    world.close()


def test_wait_for_snapshot_returns_none_when_closed() -> None:
    """Closing wakes a waiting reader without returning a stale snapshot."""
    from concurrent.futures import ThreadPoolExecutor

    commands = SceneCommands(rate=RATE)
    with ThreadPoolExecutor(1) as pool:
        waiting = pool.submit(commands.wait_for_snapshot, 0, 5)
        commands.close()
        assert waiting.result(timeout=1) is None


@pytest.mark.parametrize("columns", [(), ("a", "a")])
def test_commands_require_distinct_columns(commands: SceneCommands, columns: tuple[str, ...]) -> None:
    """A command with no columns or repeated columns cannot reserve its writes."""
    with pytest.raises(ValueError, match="distinct attribute columns"):
        commands.submit_command("c", "sig", columns, lambda view: None)
    assert not commands.has_pending()


def test_submit_command_notifies_and_deduplicates() -> None:
    """The first submission wakes the worker; a retry returns the same receipt and queues nothing."""
    woken: list[int] = []
    queue = SceneCommands(rate=RationalRate(60), on_submit=lambda: woken.append(1))
    first = queue.submit_command("c", "sig", ("a",), lambda view: None)
    again = queue.submit_command("c", "sig", ("a",), lambda view: None)
    assert again is first
    assert woken == [1]
    assert queue.stats()["pending"] == 1
    queue.close()


def test_coalesced_write_notifies_the_worker_each_time() -> None:
    """Each submission signals the worker even when it replaces a queued write."""
    woken: list[int] = []
    queue = SceneCommands(rate=RationalRate(60), on_submit=lambda: woken.append(1))
    queue.submit("/A", "value", lambda view: None)
    queue.submit("/A", "value", lambda view: None)
    assert woken == [1, 1] and queue.stats()["pending"] == 1
    queue.close()


def test_commands_sharing_a_column_apply_in_successive_activations(
    commands: SceneCommands,
) -> None:
    """Writes reserve every declared column, so an overlapping command waits for the next activation."""
    order: list[str] = []
    first = commands.submit_command("one", "s", ("a", "b"), lambda view: order.append("one"))
    second = commands.submit_command("two", "s", ("b", "c"), lambda view: order.append("two"))
    third = commands.submit_command("three", "s", ("d",), lambda view: order.append("three"))
    activate(commands, 1, 10)
    assert order == ["one", "three"]
    assert first.result(timeout=0) == 10 and third.result(timeout=0) == 10
    assert not second.done() and commands.has_pending()
    activate(commands, 2, 20)
    assert order == ["one", "three", "two"]
    assert second.result(timeout=0) == 20
    assert commands.stats()["applied"] == 3 and commands.snapshot.applied == 1


def test_receipts_wait_for_publication(commands: SceneCommands) -> None:
    """An applied command is acknowledged only once the scheduler publishes the activation."""
    future = commands.submit_command("c", "s", ("a",), lambda view: "ignored")
    commands._capture_activation(fake_view(7), 1)
    assert not future.done()
    commands._published()
    assert future.result(timeout=0) == 7


def test_capture_result_replaces_the_activation_time(commands: SceneCommands) -> None:
    """A command asking for its result resolves with the callback value instead of the time."""
    future = commands.submit_command("c", "s", ("a",), lambda view: {"pose": [1, 2]}, capture_result=True)
    activate(commands)
    assert future.result(timeout=0) == {"pose": [1, 2]}


def test_failure_in_a_fail_open_command_does_not_raise(commands: SceneCommands) -> None:
    """A command that validates before mutating may fail without stopping the activation."""

    def broken(view: Any) -> None:
        """Fail before mutating."""
        raise RuntimeError("bad value")

    failed = commands.submit_command("f", "s", ("a",), broken, fail_closed=False)
    activate(commands)
    with pytest.raises(RuntimeError, match="bad value"):
        failed.result(timeout=0)
    assert commands.stats()["rejected"] == 1


def test_fail_closed_failure_cancels_the_batch_and_raises(
    commands: SceneCommands,
) -> None:
    """A failure after mutation raises to stop the simulation and cancels every receipt in the batch."""

    def broken(view: Any) -> None:
        """Fail after mutating."""
        raise RuntimeError("partial write")

    failing = commands.submit_command("f", "s", ("a",), broken)
    sibling = commands.submit_command("g", "s", ("b",), lambda view: None)
    with pytest.raises(RuntimeError, match="partial write"):
        commands._capture_activation(fake_view(), 1)
    with pytest.raises(RuntimeError, match="partial write"):
        failing.result(timeout=0)
    with pytest.raises(ReloadingError, match="reset required"):
        sibling.result(timeout=0)


def test_a_rejected_fail_closed_command_fails_only_its_receipt(commands: SceneCommands) -> None:
    """``CommandRejectedError`` from a fail-closed command delivers the wrapped error and spares its batch."""
    error = ValueError("camera was unbound")

    def refuse(view: Any) -> None:
        """Refuse before mutating."""
        raise CommandRejectedError(error) from error

    refused = commands.submit_command("f", "s", ("a",), refuse)
    sibling = commands.submit_command("g", "s", ("b",), lambda view: None)
    activate(commands)
    with pytest.raises(ValueError, match="camera was unbound") as raised:
        refused.result(timeout=0)
    assert raised.value is error
    assert commands.stats()["rejected"] == 1 and commands.stats()["applied"] == 1
    assert commands.failure is None
    assert sibling.result(timeout=0) == 100


def test_capture_participant_runs_one_activation_per_step(
    commands: SceneCommands,
) -> None:
    """The capture generator numbers activations from one and applies writes at each step."""
    steps = commands.capture._capture(fake_view(250))
    future = commands.submit_command("c", "s", ("a",), lambda view: None)
    next(steps)
    assert commands.snapshot.activation == 1 and commands.snapshot.applied == 1
    commands.capture.on_published()
    assert future.result(timeout=0) == 250
    next(steps)
    assert commands.snapshot.activation == 2 and commands.snapshot.applied == 0


def test_capture_failure_records_the_cause_and_closes_the_queue(
    commands: SceneCommands,
) -> None:
    """A fail-closed command failure ends the worker, records why, and refuses new writes."""

    def broken(view: Any) -> None:
        """Fail after mutating."""
        raise RuntimeError("partial write")

    commands.submit_command("f", "s", ("a",), broken)
    steps = commands.capture._capture(fake_view())
    with pytest.raises(RuntimeError, match="partial write"):
        next(steps)
    assert commands.failure == "RuntimeError: partial write"
    with pytest.raises(ReloadingError):
        commands.submit_command("again", "s", ("a",), lambda view: None).result(timeout=0)


def test_stopping_the_participant_rejects_pending_commands(
    commands: SceneCommands,
) -> None:
    """When the participant worker exits, queued commands and snapshot waiters are released."""
    pending = commands.submit_command("c", "s", ("a",), lambda view: None)
    commands.capture.on_stopped()
    with pytest.raises(ReloadingError, match="stopped before"):
        pending.result(timeout=0)
    assert commands.wait_for_snapshot(0, timeout_s=0) is None


def test_closing_the_participant_closes_the_queue(commands: SceneCommands) -> None:
    """Closing the capture participant always closes its command queue, even unattached."""
    pending = commands.submit_command("c", "s", ("a",), lambda view: None)
    commands.capture.close()
    with pytest.raises(ReloadingError):
        pending.result(timeout=0)
    assert commands.stats()["pending"] == 0


def test_scene_commands_conform_to_the_authoring_command_queue() -> None:
    """``GestureCommands`` can borrow the host's queue: it has every ``CommandQueue`` parameter and a receipt ledger."""
    import inspect

    from isaacsim.viewports.authoring import CommandQueue, CommandReceipts

    queue = SceneCommands(rate=RATE)
    try:
        for protocol, implementation, method in (
            (CommandQueue, queue, "submit_command"),
            (CommandReceipts, queue.ledger, "status"),
        ):
            expected = inspect.signature(getattr(protocol, method)).parameters
            # The protocol's signature includes self; the bound implementation's does not.
            expected = {name: parameter for name, parameter in expected.items() if name != "self"}
            actual = inspect.signature(getattr(implementation, method)).parameters
            assert [(name, parameter.kind) for name, parameter in expected.items()] == [
                (name, parameter.kind) for name, parameter in actual.items() if name in expected
            ]
            # Parameters that the protocol does not name must be optional.
            assert all(
                parameter.default is not inspect.Parameter.empty
                for name, parameter in actual.items()
                if name not in expected
            )
        assert "ledger" in CommandQueue.__annotations__
    finally:
        queue.close()
