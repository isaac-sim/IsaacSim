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

"""The command inbox: how a client mutates the run state.

A client submits a command; the host applies it on its own thread at the next loop boundary. Submission never blocks,
every command carries a target simulation time, and commands are never dropped (pixels may be). Commands apply in
submission order, except that one targeting a future time waits while later immediate ones apply.
"""

from __future__ import annotations

import enum
import threading
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from isaacsim.common.profiling import ovpc

__all__ = ["Command", "CommandHandler", "CommandInbox", "LatePolicy", "TimeTarget"]


class LatePolicy(enum.Enum):
    """What to do when a command's target time has already passed."""

    #: Refuse it.
    REJECT = "reject"
    #: Apply it at the earliest achievable time.
    CLAMP_TO_EARLIEST = "clamp"


@dataclass(frozen=True)
class TimeTarget:
    """When a command is intended to take effect."""

    #: Target simulation time in nanoseconds, or None for the earliest achievable time.
    at_ns: int | None = None
    #: What to do when ``at_ns`` is already behind the simulation.
    late_policy: LatePolicy = LatePolicy.CLAMP_TO_EARLIEST

    @staticmethod
    def immediate() -> TimeTarget:
        """Return a target for the earliest achievable time.

        Returns:
            A target for the earliest achievable activation.
        """
        return TimeTarget()

    @staticmethod
    def at(time_ns: int, late_policy: LatePolicy = LatePolicy.REJECT) -> TimeTarget:
        """Return a target at ``time_ns``.

        Args:
            time_ns: Simulation time in nanoseconds.
            late_policy: What a missed target means.

        Returns:
            The target.
        """
        return TimeTarget(at_ns=int(time_ns), late_policy=late_policy)

    def is_late(self, now_ns: int) -> bool:
        """Check whether this target is behind ``now_ns``.

        Args:
            now_ns: Current simulation time in nanoseconds.

        Returns:
            Whether the target precedes the supplied time.
        """
        return self.at_ns is not None and self.at_ns < now_ns


@dataclass
class Command:
    """One submitted intent and its acknowledgement."""

    #: What to do, such as ``play``.
    verb: str
    #: Verb-specific payload.
    args: dict[str, Any] = field(default_factory=dict)
    #: When it should take effect.
    time_target: TimeTarget = field(default_factory=TimeTarget.immediate)
    #: Commands sharing a key replace one another at the queue tail; None disables it.
    coalesce_key: str | None = None
    #: Set once the command was applied, rejected or superseded.
    completed: threading.Event = field(default_factory=threading.Event)
    #: None on success, otherwise a message.
    error: str | None = None
    #: Verb-specific return value.
    result: Any = None
    #: Set once a drain reached the target; a command held back after that is never late.
    due: bool = field(default=False, repr=False)

    def finish(self, *, error: str | None = None, result: Any = None) -> None:
        """Record the outcome and release waiters.

        Args:
            error: Failure message, or None.
            result: Verb result.
        """
        self.error = error
        self.result = result
        self.completed.set()


#: Applies one command; raising marks it failed.
CommandHandler = Callable[[Command], Any]


class CommandInbox:
    """An ordered queue of intents, drained by the host loop. Thread-safe.

    Args:
        on_submit: Called after every submission, so the host loop can wake.
    """

    def __init__(self, on_submit: Callable[[], None] | None = None) -> None:
        self._lock = threading.RLock()
        self._pending: deque[Command] = deque()
        self._handlers: dict[str, CommandHandler] = {}
        self._exclusive: set[str] = set()
        self._applied = 0
        self._superseded = 0
        self._rejected = 0
        self._last_rejected: dict[str, Any] | None = None
        self._on_submit = on_submit

    @property
    def verbs(self) -> tuple[str, ...]:
        """Every registered verb, sorted."""
        with self._lock:
            return tuple(sorted(self._handlers))

    def register(self, verb: str, handler: CommandHandler, *, exclusive: bool = False) -> None:
        """Bind a verb to its handler.

        Args:
            verb: Verb name.
            handler: Applies the command on the host loop.
            exclusive: Never apply this verb in the same drain as another exclusive verb. Run-state verbs are three
                settings of one dial; applying two of them in one drain would lose the first.
        """
        with self._lock:
            self._handlers[verb] = handler
            if exclusive:
                self._exclusive.add(verb)

    def submit(self, command: Command) -> Command:
        """Queue a command and return it immediately.

        A command whose ``coalesce_key`` matches the tail replaces it; the replaced command completes with an error.

        Args:
            command: Command to queue.

        Returns:
            The queued command.

        Raises:
            KeyError: No handler is registered for the verb.
        """
        with self._lock:
            if command.verb not in self._handlers:
                raise KeyError(f"no handler registered for verb {command.verb!r}")
            tail = self._pending[-1] if self._pending else None
            if command.coalesce_key is not None and tail is not None and tail.coalesce_key == command.coalesce_key:
                tail.finish(error="superseded by a newer command")
                self._superseded += 1
                self._pending[-1] = command
            else:
                self._pending.append(command)
        if self._on_submit is not None:
            self._on_submit()
        return command

    def pending(self) -> int:
        """Return how many commands are queued.

        Returns:
            Number of queued commands.
        """
        with self._lock:
            return len(self._pending)

    def stats(self) -> dict[str, Any]:
        """Return counters a client can read to reason about backpressure.

        Returns:
            Counters and current activity metadata.
        """
        with self._lock:
            return {
                "pending": len(self._pending),
                "applied": self._applied,
                "superseded": self._superseded,
                "rejected": self._rejected,
                "last_rejected": dict(self._last_rejected) if self._last_rejected else None,
            }

    def cancel_scheduled(self, reason: str) -> list[Command]:
        """Reject every queued command that targets a time, such as when the timeline they refer to is replaced.

        Args:
            reason: Error recorded on each rejected command.

        Returns:
            The rejected commands.
        """
        with self._lock:
            rejected = [command for command in self._pending if command.time_target.at_ns is not None]
            self._pending = deque(command for command in self._pending if command.time_target.at_ns is None)
            for command in rejected:
                command.finish(error=reason)
                self._rejected += 1
                self._last_rejected = {"verb": command.verb, "error": reason}
        return rejected

    @ovpc.profile(name="CommandInbox.drain", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
    def drain(self, now_ns: int, previous_ns: int | None = None) -> list[Command]:
        """Apply every command eligible at ``now_ns``.

        A command targeting a time after ``now_ns`` stays queued. Simulation time advances in steps, so a target in
        ``[previous_ns, now_ns]`` was reached by the step since the previous drain and applies now; only a target
        before ``previous_ns`` was missed and is rejected or clamped by its policy. A second exclusive verb, and
        everything behind it, waits for the next drain. Handler exceptions are recorded on the command.

        Args:
            now_ns: Current simulation time.
            previous_ns: Simulation time of the previous drain; ``now_ns`` when omitted.

        Returns:
            The commands applied or rejected by this drain.
        """
        completed: list[Command] = []
        missed_before = now_ns if previous_ns is None else min(previous_ns, now_ns)
        with self._lock:
            ready: list[Command] = []
            deferred: deque[Command] = deque()
            exclusive_taken = False
            holding = False
            while self._pending:
                command = self._pending.popleft()
                if holding:
                    deferred.append(command)
                    continue
                target = command.time_target
                if target.at_ns is not None and target.at_ns > now_ns:
                    deferred.append(command)
                    continue
                if not command.due and target.is_late(missed_before) and target.late_policy is LatePolicy.REJECT:
                    command.finish(error=f"target {target.at_ns} is behind {missed_before}")
                    self._rejected += 1
                    self._last_rejected = {"verb": command.verb, "error": command.error}
                    completed.append(command)
                    continue
                command.due = True
                if command.verb in self._exclusive:
                    if exclusive_taken:
                        deferred.append(command)
                        holding = True
                        continue
                    exclusive_taken = True
                ready.append(command)
            self._pending = deferred
            handlers = dict(self._handlers)
        for command in ready:
            try:
                command.finish(result=handlers[command.verb](command))
                with self._lock:
                    self._applied += 1
            except Exception as error:  # noqa: BLE001 - reported as data, never raised into the loop
                command.finish(error=f"{type(error).__name__}: {error}")
                with self._lock:
                    self._rejected += 1
                    self._last_rejected = {"verb": command.verb, "error": command.error}
            completed.append(command)
        return completed
