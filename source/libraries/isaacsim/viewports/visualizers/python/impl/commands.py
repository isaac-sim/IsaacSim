# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Python Future integration for native command receipts."""

from __future__ import annotations

from concurrent.futures import Future
from functools import partial
from threading import Lock
from typing import Any

from isaacsim.viewports.visualizers.bindings._bindings import CommandLedger as _NativeLedger
from isaacsim.viewports.visualizers.bindings._bindings import CommandReceipt


def _record(lock: Lock, receipt: CommandReceipt, future: Future) -> None:
    """Copy a completed future's result, error, or cancellation onto its receipt once.

    Args:
        lock: Ledger lock that makes the pending check and the completion one step.
        receipt: Native receipt reserved for the command.
        future: Completed command future.
    """
    with lock:
        if receipt.status()["state"] != "pending":
            return
        try:
            receipt.resolve(future.result())
        except BaseException as error:
            receipt.reject(f"{type(error).__name__}: {error}")


class CommandLedger:
    """Deduplicate scene commands and expose their native receipts as Python futures.

    Results must be finite JSON-compatible values. Pending receipts are never evicted;
    completed receipts are bounded by capacity. Recovery is local to this process.

    Args:
        capacity: Maximum retained pending and completed commands.

    Raises:
        TypeError: ``capacity`` is not an integer, such as an ``int`` or ``numpy.int64``; a bool is rejected too.
        ValueError: ``capacity`` is less than 1 or greater than ``2**63 - 1``.

    Example:

    .. code-block:: python

        >>> from isaacsim.viewports.visualizers import CommandLedger

        >>> ledger = CommandLedger(capacity=16)
    """

    def __init__(self, capacity: int = 256) -> None:
        self._native = _NativeLedger(capacity)
        self._commands: dict[str, tuple[Future, CommandReceipt]] = {}
        self._lock = Lock()
        self._record_lock = Lock()
        self._closed = False

    def reserve(self, command_id: str, signature: str) -> tuple[Future, bool]:
        """Return the original future and whether this caller owns the first execution.

        Args:
            command_id: Unique command identifier.
            signature: Canonical command payload for duplicate detection.

        Returns:
            Original future and whether this caller owns the first execution.

        Raises:
            RuntimeError: The ledger is closed.
            ValueError: ``command_id`` is not 1 to 128 UTF-8 bytes long, was already used with a different
                ``signature``, or too many commands are pending.

        Example:

        .. code-block:: python

            >>> future, first = ledger.reserve("command-1", '{"move": [0, 0, 1]}')
            >>> first
            True
            >>> future.set_result({"moved": True})
            >>> ledger.reserve("command-1", '{"move": [0, 0, 1]}')[1]
            False
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("Command ledger is closed")
            reservation = self._native.reserve(command_id, signature)
            if reservation.evicted is not None:
                del self._commands[reservation.evicted]
            if reservation.first:
                future: Future = Future()
                # Bind the lock rather than the ledger, so a dropped ledger is freed without a cycle collection.
                future.add_done_callback(partial(_record, self._record_lock, reservation.receipt))
                self._commands[command_id] = (future, reservation.receipt)
            return self._commands[command_id][0], reservation.first

    def status(self, command_id: str) -> dict[str, Any]:
        """Read unknown/pending/applied/failed status without blocking or resubmitting.

        A command whose future has completed is never reported as pending.

        Args:
            command_id: Unique command identifier.

        Returns:
            Current native receipt status.

        Example:

        .. code-block:: python

            >>> ledger.status("command-1")
            {'result': {'moved': True}, 'state': 'applied'}
            >>> ledger.status("command-2")
            {'state': 'unknown'}
        """
        with self._lock:
            command = self._commands.get(command_id)
        # A future wakes its waiters before it runs done callbacks, so record a completed outcome here as well.
        if command is not None and command[0].done():
            future, receipt = command
            _record(self._record_lock, receipt, future)
        return self._native.status(command_id)

    def close(self) -> None:
        """Release completed futures and their tracebacks after the owner has stopped.

        The owner must settle pending futures before closing. Native receipt status
        remains available; new reservations are rejected.

        Raises:
            RuntimeError: A command is still pending.

        Example:

        .. code-block:: python

            >>> ledger.close()
            >>> ledger.status("command-1")["state"]
            'applied'
        """
        with self._lock:
            if any(not future.done() for future, _ in self._commands.values()):
                raise RuntimeError("Cannot close a command ledger with pending commands")
            # Done callbacks may still be running; status() can no longer reach these futures after the clear.
            for future, receipt in self._commands.values():
                _record(self._record_lock, receipt, future)
            self._closed = True
            self._commands.clear()
