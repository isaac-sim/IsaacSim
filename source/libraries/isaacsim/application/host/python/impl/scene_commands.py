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

"""Scene command queuing, receipts and snapshots, driven by an attached capture participant."""

from __future__ import annotations

import threading
from collections.abc import Callable
from concurrent.futures import Future
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

from isaacsim.application.host.impl.transport import ReloadingError
from isaacsim.simulation import PythonParticipant
from isaacsim.viewports.visualizers import CommandLedger

if TYPE_CHECKING:
    from isaacsim.simulation import RationalRate

__all__ = ["CommandSnapshot", "SceneCommands"]

#: A write applied inside an activation: called with the participant's ``SimulationView``.
WriteFunction = Callable[[Any], Any]

#: A reader run after the writes of every activation; returns entries merged into the snapshot.
Reader = Callable[[Any], dict[str, Any]]


class CommandRejectedError(Exception):
    """Refuse a command before mutation without failing its participant.

    Raise this exception only before the command stages any writes or changes other state.
    The queue rejects the command's receipt with ``error`` and continues independent commands,
    including when the refused command has ``fail_closed=True``. This exception provides no rollback.

    Args:
        error: Original error delivered to the caller's future and recorded by the command ledger.
    """

    #: Original refusal delivered to the command's caller.
    error: Exception

    def __init__(self, error: Exception) -> None:
        super().__init__(str(error))
        self.error = error


@dataclass
class PendingEdit:
    """One queued write."""

    #: Prim written.
    path: str
    #: Attribute column written.
    attribute: str
    #: Performs the write with the view.
    apply: WriteFunction
    #: Resolved with the activation time or callback result, or with the write's exception.
    futures: list[Future] = field(default_factory=list)
    #: Complete set of columns reserved by a scene command.
    columns: tuple[str, ...] = ()
    #: Fail the simulation if a command cannot complete; never render partial state.
    fail_closed: bool = False
    #: Recheck execution-time preconditions without mutating; refusal does not fail the simulation.
    validate: WriteFunction | None = None
    #: Resolve a command with its callback result instead of only its activation time.
    capture_result: bool = False


@dataclass(frozen=True)
class CommandSnapshot:
    """What one activation saw."""

    #: Number of activations so far, counting the first as 1, or 0 before the first activation.
    activation: int
    #: Owner (activation) time of the activation in nanoseconds, or -1 before the first activation.
    time_ns: int
    #: Number of writes applied in it.
    applied: int
    #: Reader outputs.
    values: dict[str, Any]


class SceneCommands:
    """Queue scene edits and acknowledge them after publication.

    Attach ``capture`` to the simulation before starting it. The scheduler owns its
    worker and closes the queue with the simulation. Close an unattached queue explicitly.

    Args:
        rate: Capture activation rate.
        on_submit: Called after a write is queued.
        participant_type: Participant implementation for this inbox; None uses the capture participant.
    """

    def __init__(
        self,
        *,
        rate: RationalRate,
        on_submit: Callable[[], None] | None = None,
        participant_type: type[PythonParticipant] | None = None,
    ) -> None:
        self.ledger = CommandLedger()
        self.capture = (participant_type or _CommandCapture)(self, rate=rate)
        self._on_submit = on_submit
        self._lock = threading.Lock()
        self._condition = threading.Condition(self._lock)
        self._pending: list[PendingEdit] = []
        self._readers: dict[str, Reader] = {}
        self._snapshot = CommandSnapshot(0, -1, 0, {})
        self._failure: str | None = None
        self._closed = False
        self._applied = 0
        self._rejected = 0
        self._receipts: list[tuple[Future, Any]] = []

    @property
    def snapshot(self) -> CommandSnapshot:
        """The newest published snapshot."""
        with self._lock:
            return self._snapshot

    @property
    def failure(self) -> str | None:
        """Why the worker stopped abnormally, or None."""
        with self._lock:
            return self._failure

    def add_reader(self, name: str, reader: Reader) -> None:
        """Run ``reader`` after the writes of every activation and publish its result under ``name``.

        Args:
            name: Snapshot key.
            reader: Called with the view; exceptions are published as ``{"error": message}``.
        """
        with self._lock:
            self._readers[name] = reader

    def submit(self, path: str, attribute: str, apply: WriteFunction) -> Future:
        """Queue a write for the next activation, coalescing pending writes to the same column.

        A pending write for the same ``(path, attribute)`` is replaced, last writer wins: only the latest
        ``apply`` runs, and the futures of superseded writes resolve with its outcome.

        Args:
            path: Prim written.
            attribute: Attribute column written.
            apply: Performs the write with the view.

        Returns:
            A future resolved with the owner (activation) time once published, or with the exception of the write
            that ran. It fails with ``ReloadingError`` if the queue is closed, and with
            ``ReloadingError("Scene command failed; reset required")`` if a fail-closed command in the same
            activation batch fails, even when this write already ran.
        """
        future: Future = Future()
        with self._lock:
            if self._closed:
                future.set_exception(ReloadingError("The simulation is not running"))
                return future
            queued = next(
                (
                    item
                    for item in self._pending
                    if not item.columns and (item.path, item.attribute) == (path, attribute)
                ),
                None,
            )
            if queued is not None:
                queued.apply = apply
                queued.futures.append(future)
            else:
                self._pending.append(PendingEdit(path, attribute, apply, [future]))
        if self._on_submit is not None:
            self._on_submit()
        return future

    def submit_command(
        self,
        command_id: str,
        signature: str,
        columns: tuple[str, ...],
        apply: WriteFunction,
        *,
        fail_closed: bool = True,
        validate: WriteFunction | None = None,
        capture_result: bool = False,
    ) -> Future:
        """Serialize one non-coalescing scene command in a single participant activation.

        Validate all values before writing. The callback owns every declared column
        for the activation. Failure stops simulation before downstream participants
        can consume partial state; reset is required, not an implied rollback. Before any mutation, the
        callback may raise ``CommandRejectedError`` to refuse only its command with the wrapped error.

        Args:
            command_id: Stable identifier used to query or retry this operation.
            signature: Canonical generation, targets, and values for deduplication.
            columns: Every attribute column written by the callback.
            apply: Validated command executed with the active simulation view.
            fail_closed: Stop simulation on failure; false only for operations validating before mutation.
            validate: Optional execution-time precondition checked before entering the mutation phase.
            capture_result: Retain the callback's result in the receipt, for capabilities returning typed outcomes.

        Returns:
            Retained receipt future; duplicate requests return the same future.

        Raises:
            ValueError: If ``columns`` is empty or contains duplicates, or the command ledger rejects
                ``command_id`` (invalid length, reused with a different ``signature``, or too many pending).
        """
        if not columns or len(set(columns)) != len(columns):
            raise ValueError("Scene commands require distinct attribute columns")
        with self._lock:
            if self._closed:
                future: Future = Future()
                future.set_exception(ReloadingError("The simulation is not running"))
                return future
            future, first = self.ledger.reserve(command_id, signature)
            if not first:
                return future
            self._pending.append(
                PendingEdit(command_id, columns[0], apply, [future], columns, fail_closed, validate, capture_result)
            )
        if self._on_submit is not None:
            self._on_submit()
        return future

    def has_pending(self) -> bool:
        """Whether writes are waiting for an activation.

        Returns:
            Whether an activation has queued writes to apply.
        """
        with self._lock:
            return bool(self._pending)

    def stats(self) -> dict[str, Any]:
        """Return write counters and the newest activation.

        Returns:
            Counters and current activity metadata.
        """
        with self._lock:
            return {
                "pending": len(self._pending),
                "applied": self._applied,
                "rejected": self._rejected,
                "activation": self._snapshot.activation,
                "time_ns": self._snapshot.time_ns,
                "failure": self._failure,
            }

    def wait_for_snapshot(self, newer_than: int, timeout_s: float) -> CommandSnapshot | None:
        """Block until an activation newer than ``newer_than`` publishes.

        Args:
            newer_than: Activation count already seen.
            timeout_s: Seconds to wait.

        Returns:
            The snapshot, or None on timeout or close.
        """
        with self._condition:
            if (
                self._condition.wait_for(
                    lambda: self._closed or self._snapshot.activation > newer_than, timeout=timeout_s
                )
                and not self._closed
                and self._snapshot.activation > newer_than
            ):
                return self._snapshot
            return None

    def close(self) -> None:
        """Cancel queued and unpublished work; the scheduler owns worker shutdown."""
        with self._lock:
            self._closed = True
            self._readers.clear()
            pending, self._pending = self._pending, []
            receipts, self._receipts = self._receipts, []
            self._condition.notify_all()
        error = ReloadingError("The simulation stopped before the command was published")
        for future in [future for item in pending for future in item.futures] + [future for future, _ in receipts]:
            if not future.done():
                future.set_exception(error)
        self.ledger.close()

    def _published(self) -> None:
        """Acknowledge commands only after the scheduler seals their output."""
        with self._lock:
            receipts, self._receipts = self._receipts, []
        for future, result in receipts:
            if not future.done():
                future.set_result(result)

    def _take_batch(self) -> tuple[list[PendingEdit], dict[str, Reader]]:
        """Take at most one queued write per attribute column, in queue order, and the readers.

        Returns:
            The coalesced writes and registered readers.
        """
        with self._lock:
            batch: list[PendingEdit] = []
            columns: set[str] = set()
            remaining: list[PendingEdit] = []
            for item in self._pending:
                requested = set(item.columns or (item.attribute,))
                if requested & columns:
                    remaining.append(item)
                else:
                    batch.append(item)
                # Deferred writes also reserve their columns, preserving per-column order.
                columns.update(requested)
            self._pending = remaining
            readers = dict(self._readers)
        return batch, readers

    def _capture_activation(self, view: Any, activation: int) -> None:
        """Apply one batch and collect readers using this activation's input.

        Args:
            view: Active simulation view.
            activation: Sequential activation number.
        """
        time_ns = int(view.current_time)
        batch, readers = self._take_batch()
        applied = 0
        for item in batch:
            fail_closed = False
            try:
                if item.validate is not None:
                    item.validate(view)
                fail_closed = item.fail_closed
                result = item.apply(view)
            except Exception as error:
                if isinstance(error, CommandRejectedError):
                    fail_closed = False
                    error = error.error
                for future in item.futures:
                    if not future.done():
                        future.set_exception(error)
                with self._lock:
                    self._rejected += 1
                if fail_closed:
                    for waiting in batch:
                        for future in waiting.futures:
                            if not future.done():
                                future.set_exception(ReloadingError("Scene command failed; reset required"))
                    raise
                continue
            with self._lock:
                self._receipts.extend((future, result if item.capture_result else time_ns) for future in item.futures)
            applied += 1
        values = {}
        for name, reader in readers.items():
            try:
                values[name] = reader(view)
            except Exception as error:
                values[name] = {"error": f"{type(error).__name__}: {error}"}
        with self._condition:
            self._applied += applied
            self._snapshot = CommandSnapshot(activation, time_ns, applied, values)
            self._condition.notify_all()


class _CommandCapture(PythonParticipant):
    """Run a command inbox through the ordinary scheduler lifecycle."""

    def __init__(self, commands: SceneCommands, *, rate: RationalRate) -> None:
        self._commands = commands
        super().__init__(self._capture, rate=rate)

    def _capture(self, view: Any) -> Any:
        activation = 0
        try:
            while True:
                activation += 1
                self._commands._capture_activation(view, activation)
                yield
        except Exception as error:
            with self._commands._lock:
                self._commands._failure = f"{type(error).__name__}: {error}"
            self._commands.close()
            raise

    def on_published(self) -> None:
        self._commands._published()

    def on_stopped(self) -> None:
        """Reject pending requests as soon as the participant worker exits."""
        self._commands.close()

    def close(self) -> None:
        try:
            super().close()
        finally:
            self._commands.close()
