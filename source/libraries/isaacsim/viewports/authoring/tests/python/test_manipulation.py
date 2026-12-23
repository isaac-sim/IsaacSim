# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise native gesture ownership, lifetime, and snapshot isolation."""

from __future__ import annotations

import gc
import math
import weakref
from collections.abc import Callable
from concurrent.futures import Future
from types import MappingProxyType, SimpleNamespace
from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.authoring import CommandQueue, GestureCommands, LiveManipulation, pose_values


class NativeBackend:
    """Use opaque visualizer identifiers without USD or a rendering engine."""

    def __init__(self) -> None:
        self.pose = (np.zeros((1, 3)), np.array([[0, 0, 0, 1.0]]))
        self.writes = []

    def capture(self, path: str) -> tuple[np.ndarray, np.ndarray]:
        """Return the initial pose for the requested object.

        Args:
            path: Object identifier.

        Returns:
            Captured position and orientation arrays.
        """
        assert path == "visualizer-object"
        return self.pose

    def hold(self, path: str, position: np.ndarray, orientation: np.ndarray, view: SimpleNamespace) -> None:
        """Accept a pose from the native controller.

        Args:
            path: Object identifier.
            position: Position array.
            orientation: Quaternion array in xyzw order.
            view: Test activation view.
        """
        self.pose = position.copy(), orientation.copy()
        self.writes.append(view.current_time)

    def restore(self, path: str, captured: tuple[np.ndarray, np.ndarray], view: SimpleNamespace) -> None:
        """Accept cancellation of an active gesture.

        Args:
            path: Object identifier.
            captured: Previously captured pose.
            view: Test activation view.
        """
        self.hold(path, *captured, view)

    def flush(self, view: SimpleNamespace) -> None:
        """Complete the activation without a simulation backend.

        Args:
            view: Test activation view.
        """


class Ledger:
    """Deduplicate commands by identifier, like the application's command ledger."""

    def __init__(self) -> None:
        self.commands: dict[str, tuple[str, Future]] = {}

    def reserve(self, identifier: str, signature: str) -> tuple[Future, bool]:
        """Return the receipt of a command, creating it for a new identifier.

        Args:
            identifier: Command identifier.
            signature: Command payload signature.

        Returns:
            The receipt and whether the identifier is new.

        Raises:
            ValueError: The identifier was reserved with another signature.
        """
        if identifier in self.commands:
            reserved, future = self.commands[identifier]
            if reserved != signature:
                raise ValueError("command_id was reused with a different command")
            return future, False
        future = Future()
        self.commands[identifier] = signature, future
        return future, True

    def status(self, identifier: str) -> dict[str, Any]:
        """Report whether a command is unknown, pending or done.

        Args:
            identifier: Command identifier.

        Returns:
            Dictionary with the command's ``state``.
        """
        if identifier not in self.commands:
            return {"state": "unknown"}
        return {"state": "done" if self.commands[identifier][1].done() else "pending"}


class Queue:
    """Minimal adapter for isolated core tests."""

    def __init__(self) -> None:
        self.ledger = Ledger()
        self.pending = []

    def submit_command(
        self, identifier: str, signature: str, columns: tuple[str, ...], apply: Callable, **options: Any
    ) -> Future:
        """Reserve a receipt and enqueue only the first submission.

        Args:
            identifier: Command identifier.
            signature: Command payload signature.
            columns: Written attribute columns.
            apply: Queued operation.
            **options: Command execution options.

        Returns:
            Receipt for the queued operation.
        """
        future, first = self.ledger.reserve(identifier, signature)
        if first:
            self.pending.append((future, apply, options.get("validate")))
        return future

    def activate(self) -> None:
        """Execute queued operations against one test activation."""
        pending, self.pending = self.pending, []
        for future, apply, validate in pending:
            try:
                view = SimpleNamespace(current_time=42)
                if validate:
                    validate(view)
                future.set_result(apply(view))
            except Exception as error:
                future.set_exception(error)


def test_native_adapter_uses_ordered_immutable_owner_scoped_commands() -> None:
    """Native adapter uses ordered immutable owner scoped commands."""
    backend, queue = NativeBackend(), Queue()
    # A fixed clock, so a pause under load cannot expire the 3 second lease between begin and update.
    live = LiveManipulation(backend, clock=lambda: 0.0)
    queue_protocol: CommandQueue = queue
    commands = GestureCommands(queue_protocol, live.apply, columns=("pose",))
    body = {"command_id": "begin", "action": "begin", "path": "visualizer-object", "gesture": "drag", "sequence": 0}
    first = commands.submit("owner", body)
    assert commands.submit("owner", body) is first
    assert not backend.writes
    body["path"] = "mutated after submission"
    queue.activate()
    assert first.result()["activation_time_ns"] == "42"
    assert commands.status("owner", "begin")["state"] == "done"
    assert commands.status("other", "begin")["state"] == "unknown"
    update = {
        "command_id": "update",
        "action": "update",
        "path": "visualizer-object",
        "gesture": "drag",
        "sequence": 1,
        "position": [1, 2, 3],
        "orientation": [0, 0, 0, 1],
    }
    receipt = commands.submit("owner", update)
    queue.activate()
    assert receipt.result()["position"] == [1, 2, 3]
    receipt = commands.submit("other", {**update, "action": "cancel", "sequence": 2})
    queue.activate()
    with pytest.raises(ValueError, match="belongs"):
        receipt.result()
    receipt = commands.submit("owner", {**update, "command_id": "cancel", "action": "cancel", "sequence": 2})
    queue.activate()
    receipt.result()
    np.testing.assert_array_equal(backend.pose[0], [[0, 0, 0]])


def test_invalid_update_preserves_sequence_and_lease() -> None:
    """Invalid update preserves sequence and lease."""
    backend, now = NativeBackend(), [0.0]
    live = LiveManipulation(backend, clock=lambda: now[0])
    view = SimpleNamespace(current_time=1)
    body = {"action": "begin", "path": "visualizer-object", "gesture": "drag", "sequence": 0}
    live.apply("owner", body, view)
    update = dict(body, action="update", sequence=1, position=[1, 2, 3], orientation=[0, 0, 0, 0])
    with pytest.raises(ValueError, match="unit"):
        live.apply("owner", update, view)
    live.apply("owner", {**update, "orientation": [0, 0, 0, 1]}, view)
    now[0] = 4
    assert live.tick(view)["held"] == []


def test_updates_reach_a_backend_that_froze_or_changed_its_borrowed_arrays() -> None:
    """A later hold carries its own pose after a backend changed the arrays or marked them read-only."""

    class FreezingBackend(NativeBackend):
        """Backend that changes the borrowed arrays and marks them read-only after reading them."""

        def __init__(self) -> None:
            super().__init__()
            self.kept: np.ndarray | None = None

        def hold(self, path: str, position: np.ndarray, orientation: np.ndarray, view: SimpleNamespace) -> None:
            """Record the pose, then change and freeze the borrowed arrays.

            Args:
                path: Object identifier.
                position: Position array.
                orientation: Quaternion array in xyzw order.
                view: Test activation view.
            """
            super().hold(path, position, orientation, view)
            # Only the first hold changes and freezes the arrays; later holds receive the same arrays.
            if self.kept is None:
                self.kept = position
                position[...] = -1
                position.setflags(write=False)
                orientation.setflags(write=False)

    backend = FreezingBackend()
    live = LiveManipulation(backend, clock=lambda: 0)
    view = SimpleNamespace(current_time=1)
    body = {"action": "begin", "path": "visualizer-object", "gesture": "drag", "sequence": 0}
    live.apply("owner", body, view)
    for sequence, position in enumerate(([1, 2, 3], [4, 5, 6]), start=1):
        live.apply(
            "owner",
            dict(body, action="update", sequence=sequence, position=position, orientation=[0, 1, 0, 0]),
            view,
        )
        np.testing.assert_array_equal(backend.pose[0], [position])
        np.testing.assert_array_equal(backend.pose[1], [[0, 1, 0, 0]])
    # An array the backend kept stays valid after the object is released and its arrays are dropped.
    live.apply("owner", dict(body, action="end", sequence=3), view)
    gc.collect()
    np.testing.assert_array_equal(backend.kept, [[4, 5, 6]])


def test_execution_guard_rejects_queued_native_gesture() -> None:
    """Execution guard rejects queued native gesture."""
    backend, queue = NativeBackend(), Queue()

    def changed(view: SimpleNamespace) -> None:
        """Reject a command whose scene changed before activation.

        Args:
            view: Test activation view.
        """
        raise ValueError("Scene changed")

    commands = GestureCommands(queue, LiveManipulation(backend).apply, columns=("pose",), validate=changed)
    receipt = commands.submit(
        "owner", {"command_id": "1", "action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0}
    )
    queue.activate()
    with pytest.raises(ValueError, match="Scene changed"):
        receipt.result()
    assert not backend.writes


def test_native_controller_releases_python_host_and_clock_cycles() -> None:
    """Native controller releases python host and clock cycles."""
    import gc

    backend = NativeBackend()
    backend.live = LiveManipulation(backend, clock=lambda: 0.0)
    reference = weakref.ref(backend)
    assert backend.live.backend is backend
    backend.live.apply(
        "owner",
        {"action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0},
        SimpleNamespace(current_time=1),
    )
    del backend
    gc.collect()
    assert reference() is None


def test_native_inspection_snapshot_is_detached_and_selection_tickets_are_stale_safe() -> None:
    """Native inspection snapshot is detached and selection tickets are stale safe."""
    from isaacsim.viewports.authoring import PropertyInspection

    # A fixed clock, so a pause under load cannot expire the demand before collect.
    cache = PropertyInspection(clock=lambda: 0.0)
    assert cache.request("owner", ["opaque-object"], ["pose"]) == ({"state": "pending"}, True)
    demand = cache.collect()[0]
    snapshot = {"state": "ready", "values": [1, 2, 3]}
    cache.publish(demand, snapshot)
    snapshot["values"][0] = 9
    result, wake = cache.request("owner", ["opaque-object"], ["pose"])
    assert result["values"] == [1, 2, 3] and not wake
    result["values"][0] = 8
    assert cache.request("owner", ["opaque-object"], ["pose"])[0]["values"] == [1, 2, 3]
    cache.request("owner", ["other"], ["pose"])
    cache.publish(demand, snapshot)
    assert cache.request("owner", ["other"], ["pose"])[0]["state"] == "pending"


def test_native_inspection_expires_demand_on_its_clock() -> None:
    """Demand lasts 2 seconds on the registry's clock; the clock's errors and non-finite times reach the caller."""
    from isaacsim.viewports.authoring import PropertyInspection

    now: list[Any] = [10.0]
    cache = PropertyInspection(clock=lambda: now[0])
    cache.request("owner", ["opaque-object"], ["pose"])
    now[0] = 11.9
    assert [demand.paths for demand in cache.collect()] == [["opaque-object"]]
    now[0] = 12.0
    assert cache.collect() == []
    now[0] = math.inf
    with pytest.raises(ValueError, match="finite"):
        cache.request("owner", ["opaque-object"], ["pose"])

    def failing() -> float:
        raise RuntimeError("clock failed")

    with pytest.raises(RuntimeError, match="clock failed"):
        PropertyInspection(clock=failing).collect()
    for result in (True, np.bool_(True), "1.0"):
        with pytest.raises(TypeError, match="must return a float"):
            PropertyInspection(clock=lambda value=result: value).collect()


def test_native_inspection_releases_a_clock_that_refers_to_its_owner() -> None:
    """The registry reports its clock to the GC, so a bound-method clock of its owner does not leak the owner."""
    from isaacsim.viewports.authoring import PropertyInspection

    class Owner:
        """Keeps a registry whose clock is one of the owner's methods."""

        def __init__(self) -> None:
            self.core = PropertyInspection(clock=self.clock)

        def clock(self) -> float:
            """Return a fixed time.

            Returns:
                Seconds.
            """
            return 0.0

    owner = Owner()
    owner.core.request("owner", ["opaque-object"], ["pose"])
    assert [demand.paths for demand in owner.core.collect()] == [["opaque-object"]]
    assert any(item == owner.clock for item in gc.get_referents(owner.core))
    reference = weakref.ref(owner)
    del owner
    gc.collect()
    assert reference() is None


def test_native_controller_reports_its_python_references_to_the_gc() -> None:
    """The controller's GC traversal reaches its backend, clock, held arrays and captured state."""

    class CapturingBackend(NativeBackend):
        """Backend whose captured state is a marker object, so the test can find it among the referents."""

        def __init__(self) -> None:
            super().__init__()
            self.marker = object()

        def capture(self, path: str) -> tuple[np.ndarray, np.ndarray, object]:
            """Return the current pose and the marker as the cancellation state.

            Args:
                path: Object identifier.

            Returns:
                Position, orientation, and the marker.
            """
            position, orientation = super().capture(path)[:2]
            return position, orientation, self.marker

    backend = CapturingBackend()

    def clock() -> float:
        return 0.0

    live = LiveManipulation(backend, clock=clock)
    live.apply(
        "owner",
        {"action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0},
        SimpleNamespace(current_time=1),
    )
    referents = gc.get_referents(live)
    assert any(item is backend for item in referents)
    assert any(item is clock for item in referents)
    # The held arrays are a (position, orientation, path) tuple; the captured state is capture's tuple.
    assert any(isinstance(item, tuple) and item[-1] == "visualizer-object" for item in referents)
    assert any(isinstance(item, tuple) and item[-1] is backend.marker for item in referents)


def test_native_controller_releases_a_cycle_through_captured_state() -> None:
    """A controller that is only reachable through its own captured state is collected."""

    class Holder:
        """Captured state that refers back to the controller."""

        live: Any = None

    class CyclicBackend(NativeBackend):
        """Backend whose captured state refers back to the controller."""

        def __init__(self) -> None:
            super().__init__()
            self.holder = Holder()

        def capture(self, path: str) -> tuple[np.ndarray, np.ndarray, Holder]:
            """Return the current pose and a holder of the controller.

            Args:
                path: Object identifier.

            Returns:
                Position, orientation, and the holder.
            """
            position, orientation = super().capture(path)[:2]
            return position, orientation, self.holder

    backend = CyclicBackend()
    live = LiveManipulation(backend, clock=lambda: 0.0)
    backend.holder.live = live
    live.apply(
        "owner",
        {"action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0},
        SimpleNamespace(current_time=1),
    )
    reference = weakref.ref(backend.holder)
    del live, backend
    gc.collect()
    assert reference() is None


def test_clock_errors_reach_the_caller_without_changing_leases() -> None:
    """A clock error or a time that is not finite fails the call; the held object keeps its lease."""
    now: list[Any] = [0.0]
    live = LiveManipulation(NativeBackend(), clock=lambda: now[0])
    view = SimpleNamespace(current_time=1)
    live.apply("owner", {"action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0}, view)
    for value in (math.nan, math.inf):
        now[0] = value
        with pytest.raises(ValueError, match="finite"):
            live.release_expired()
        with pytest.raises(ValueError, match="finite"):
            live.tick(view)
    now[0] = "not a time"
    with pytest.raises(TypeError, match="clock must return a float"):
        live.apply("owner", {"action": "heartbeat", "path": "visualizer-object", "gesture": "g", "sequence": 1}, view)
    now[0] = 2.9
    assert live.release_expired() == {"held": ["visualizer-object"]}
    now[0] = 3.0
    assert live.release_expired() == {"held": []}


def test_native_controller_releases_failed_command_traceback_cycle() -> None:
    """Native controller releases failed command traceback cycle."""
    import gc

    def create() -> weakref.ReferenceType:
        """Build a controller cycle retaining a failed command traceback.

        Returns:
            Weak reference to the cyclic adapter.
        """
        backend = NativeBackend()
        backend.live = LiveManipulation(backend)
        backend.failure = Future()
        body = {"action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0}
        view = SimpleNamespace(current_time=1)
        backend.live.apply("owner", body, view)
        try:
            backend.live.apply("other", dict(body, action="end", sequence=1), view)
        except ValueError as error:
            backend.failure.set_exception(error)
        return weakref.ref(backend)

    reference = create()
    gc.collect()
    assert reference() is None


def test_distinct_held_poses_reuse_borrowed_buffers_and_release_them_on_expiration() -> None:
    """Distinct held poses reuse borrowed buffers and release them on expiration."""

    class Backend:
        """Minimal adapter for isolated core tests."""

        def __init__(self) -> None:
            self.buffers = {}

        def capture(self, path: str) -> tuple[np.ndarray, np.ndarray]:
            """Return the initial pose for the requested object.

            Args:
                path: Object identifier.

            Returns:
                Captured position and orientation arrays.
            """
            return np.array([[float(path), 0, 0]]), np.array([[0, 0, 0, 1]])

        def hold(self, path: str, position: np.ndarray, orientation: np.ndarray, view: SimpleNamespace) -> None:
            """Accept a pose from the native controller.

            Args:
                path: Object identifier.
                position: Position array.
                orientation: Quaternion array in xyzw order.
                view: Test activation view.
            """
            # Each hold receives the held pose, although the previous hold changed the borrowed arrays.
            assert position[0, 0] == float(path) and orientation[0, 3] == 1
            position[0, 0] = orientation[0, 3] = -1
            if path in self.buffers:
                assert self.buffers[path]() is position
            self.buffers[path] = weakref.ref(position)

        def flush(self, view: SimpleNamespace) -> None:
            """Complete the activation without a simulation backend.

            Args:
                view: Test activation view.
            """

    now, backend = [0.0], Backend()
    live = LiveManipulation(backend, clock=lambda: now[0])
    for path in ("1", "2"):
        live.apply(
            "owner", {"action": "begin", "path": path, "gesture": path, "sequence": 0}, SimpleNamespace(current_time=1)
        )
    live.tick(SimpleNamespace(current_time=2))
    assert all(reference() is not None for reference in backend.buffers.values())
    now[0] = 4
    live.tick(SimpleNamespace(current_time=3))
    assert all(reference() is None for reference in backend.buffers.values())


def test_native_gesture_history_matches_exposed_limit() -> None:
    """Retain duplicate protection up to the exposed capacity, then retire the oldest identifier."""
    live = LiveManipulation(NativeBackend(), clock=lambda: 0)
    view = SimpleNamespace(current_time=1)
    command = {"action": "begin", "path": "visualizer-object", "gesture": "0", "sequence": 0}
    for index in range(live.gesture_history_limit):
        current = {**command, "gesture": str(index)}
        live.apply("owner", current, view)
        live.apply("owner", {**current, "action": "end", "sequence": 1}, view)
    with pytest.raises(ValueError, match="already"):
        live.apply("owner", command, view)
    overflow = {**command, "gesture": "overflow"}
    live.apply("owner", overflow, view)
    live.apply("owner", {**overflow, "action": "end", "sequence": 1}, view)
    live.apply("owner", command, view)


@pytest.mark.parametrize(
    ("owner", "command"),
    [
        ("", {"command_id": "1"}),
        ("owner", {}),
        ("owner", {"command_id": ""}),
        ("owner", {"command_id": 1}),
        ("owner", {"command_id": "1", "position": [float("nan"), 0, 0]}),
    ],
)
def test_gesture_commands_reject_missing_identities_and_non_finite_numbers(owner: Any, command: dict) -> None:
    """A command without a nonempty owner and identifier, or with a non-finite number, is not queued.

    Args:
        owner: Submitting identity.
        command: Submitted command.
    """
    queue = Queue()
    commands = GestureCommands(queue, LiveManipulation(NativeBackend()).apply, columns=("pose",))
    with pytest.raises(ValueError):
        commands.submit(owner, command)
    assert not queue.pending


@pytest.mark.parametrize(
    ("owner", "command", "match"),
    [
        ("owner", {"command_id": "1", "value": object()}, "JSON serializable"),
        (7, {"command_id": "1"}, "Owner must be a string"),
        ("owner", [("command_id", "1")], "must be a mapping"),
    ],
)
def test_gesture_commands_reject_arguments_of_the_wrong_type(owner: Any, command: Any, match: str) -> None:
    """A non-string owner, a command that is not a mapping, or a value JSON cannot encode raises TypeError.

    Args:
        owner: Submitting identity.
        command: Submitted command.
        match: Expected message fragment.
    """
    queue = Queue()
    commands = GestureCommands(queue, LiveManipulation(NativeBackend()).apply, columns=("pose",))
    with pytest.raises(TypeError, match=match):
        commands.submit(owner, command)
    assert not queue.pending


def test_gesture_commands_copy_a_read_only_mapping() -> None:
    """A read-only mapping is submitted as a copy, like a dict."""
    backend, queue = NativeBackend(), Queue()
    commands = GestureCommands(queue, LiveManipulation(backend).apply, columns=("pose",))
    body = {"command_id": "1", "action": "begin", "path": "visualizer-object", "gesture": "g", "sequence": 0}
    receipt = commands.submit("owner", MappingProxyType(body))
    queue.activate()
    assert receipt.result()["activation_time_ns"] == "42"


@pytest.mark.parametrize(
    ("body", "error", "match"),
    [
        ({"sequence": None}, ValueError, "sequence"),
        ({"sequence": 1.0}, ValueError, "sequence"),
        ({"sequence": True}, ValueError, "sequence"),
        ({"sequence": -1}, ValueError, "sequence"),
        ({"sequence": 2**64}, ValueError, "64 bits"),
        ({"action": 5}, ValueError, "action must be a string"),
        ({"path": b"visualizer-object"}, ValueError, "path must be a string"),
        ({"gesture": None}, ValueError, "gesture"),
        ({"gesture": ""}, ValueError, "gesture"),
        ({"action": "jump"}, ValueError, "action"),
        ({"path": ""}, ValueError, "object identifier"),
    ],
)
def test_apply_rejects_malformed_commands(body: dict, error: type[Exception], match: str) -> None:
    """A malformed command is rejected before it reaches the backend.

    Args:
        body: Fields replacing those of a valid begin command; None removes the field.
        error: Expected exception type.
        match: Expected message fragment.
    """
    backend = NativeBackend()
    live = LiveManipulation(backend, clock=lambda: 0)
    command = {"action": "begin", "path": "visualizer-object", "gesture": "drag", "sequence": 0}
    command = {key: value for key, value in {**command, **body}.items() if value is not None}
    with pytest.raises(error, match=match):
        live.apply("owner", command, SimpleNamespace(current_time=1))
    assert live.tick(SimpleNamespace(current_time=2))["held"] == []
    assert not backend.writes


@pytest.mark.parametrize("missing", ["action", "path"])
def test_apply_raises_key_error_for_a_missing_action_or_path(missing: str) -> None:
    """A command without an action or object identifier raises KeyError.

    Args:
        missing: Field removed from a valid begin command.
    """
    live = LiveManipulation(NativeBackend(), clock=lambda: 0)
    command = {"action": "begin", "path": "visualizer-object", "gesture": "drag", "sequence": 0}
    del command[missing]
    with pytest.raises(KeyError):
        live.apply("owner", command, SimpleNamespace(current_time=1))


def test_update_requires_a_finite_pose_and_reports_the_held_pose() -> None:
    """An update without a pose is rejected; a valid one returns the held pose and ``tick`` lists the object."""
    backend = NativeBackend()
    live = LiveManipulation(backend, clock=lambda: 0)
    view = SimpleNamespace(current_time=1)
    begin = {"action": "begin", "path": "visualizer-object", "gesture": "drag", "sequence": 0}
    live.apply("owner", begin, view)
    update = {**begin, "action": "update", "sequence": 1}
    with pytest.raises(ValueError, match="position"):
        live.apply("owner", update, view)
    result = live.apply("owner", {**update, "position": [1, 2, 3], "orientation": [0, 0, 0, 1]}, view)
    assert result == {"position": [1.0, 2.0, 3.0], "orientation": [0.0, 0.0, 0.0, 1.0]}
    assert live.release_expired() == {"held": ["visualizer-object"]}
    assert live.tick(SimpleNamespace(current_time=2)) == {"held": ["visualizer-object"]}


def test_pose_values_validates_and_renormalizes_a_pose() -> None:
    """``pose_values`` returns float32 row arrays and rejects values it cannot hold."""
    position, orientation = pose_values([1, 2, 3], np.array([0, 0, 0, 1.0005]))
    assert position.dtype == np.float32 and position.shape == (1, 3)
    assert orientation.dtype == np.float32 and orientation.shape == (1, 4)
    np.testing.assert_allclose(position, [[1, 2, 3]])
    np.testing.assert_allclose(np.linalg.norm(orientation), 1.0, rtol=1e-6)
    for invalid in (
        ([1, 2], [0, 0, 0, 1]),
        ([1, 2, float("inf")], [0, 0, 0, 1]),
        ([1, 2, 3], [0, 0, 0, 2]),
        ([1, 2, 3], "text"),
    ):
        with pytest.raises(ValueError):
            pose_values(*invalid)
    with pytest.raises(TypeError):
        pose_values([1, 2, 3], None)
