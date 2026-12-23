# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Submit gestures through a borrowed orchestration command queue."""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping
from concurrent.futures import Future
from typing import TYPE_CHECKING, Any, Protocol

if TYPE_CHECKING:
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.viewports.authoring.impl.manipulation import ActivationView

__all__ = ["CommandQueue", "CommandReceipts", "GestureCommands"]


class CommandReceipts(Protocol):
    """Receipts of the commands that a ``CommandQueue`` accepted."""

    def status(self, command_id: str) -> dict[str, Any]:
        """Read a command's state without blocking or resubmitting it.

        Args:
            command_id: Identifier passed to ``CommandQueue.submit_command``.

        Returns:
            Dictionary with the command's ``state``, ``"unknown"`` for an identifier the queue never accepted.
        """
        ...


class CommandQueue(Protocol):
    """World-scoped queue that runs each command once in a participant activation, such as the application host's.

    ``GestureCommands`` borrows it to submit gestures.
    """

    #: Receipts of the accepted commands.
    ledger: CommandReceipts

    def submit_command(
        self,
        command_id: str,
        signature: str,
        columns: tuple[str, ...],
        apply: Callable[[ISimulationView], dict[str, Any]],
        *,
        fail_closed: bool,
        validate: Callable[[ISimulationView], None] | None,
        capture_result: bool,
    ) -> Future[dict[str, Any]]:
        """Queue a command, or return the receipt of an identical command with the same identifier.

        Args:
            command_id: Stable identifier used to query or retry the command.
            signature: Canonical command text; reusing ``command_id`` with another signature is rejected.
            columns: Attribute columns that ``apply`` writes in its activation.
            apply: Callback run with the activation's simulation view.
            fail_closed: Whether a failure stops the simulation.
            validate: Optional check run in the activation before ``apply``.
            capture_result: Whether the receipt keeps the result of ``apply``.

        Returns:
            Receipt that completes with the result of ``apply`` or its exception.
        """
        ...


class GestureCommands:
    """Share ordered gesture submission between image overlays and native controls.

    The application supplies an authenticated owner and a world-scoped command queue. A
    renderer or visualizer adapter maps its native selection to an object identifier
    in ``path``; the identifier need not be a USD path. Only the queued callback
    accesses scene data. Closing the world must cancel pending commands.

    Args:
        worker: Scene command queue providing ``submit_command`` and a ``ledger`` of receipts.
        apply: Gesture callback receiving owner, command, and active simulation view, such as
            ``LiveManipulation.apply``.
        columns: Attribute columns the callback may write in one activation; the queue validates them.
        validate: Optional activation-time check for scene identity and edit mode.

    Example:

        .. code-block:: python

            commands = GestureCommands(worker, manipulation.apply, columns=("live-pose",))
            future = commands.submit("client", {
                "command_id": "1", "action": "begin", "path": "robot-link",
                "gesture": "drag-1", "sequence": 0,
            })
    """

    def __init__(
        self,
        worker: CommandQueue,
        apply: Callable[[str, dict[str, Any], ActivationView], dict[str, Any]],
        *,
        columns: tuple[str, ...],
        validate: Callable[[ActivationView], None] | None = None,
    ) -> None:
        self._worker = worker
        self._apply = apply
        self._columns = columns
        self._validate = validate

    def submit(self, owner: str, command: Mapping[str, Any]) -> Future[dict[str, Any]]:
        """Queue an immutable command and return its deduplicated activation receipt.

        The command is copied when it is submitted; later changes to ``command`` do not reach the queue.

        Args:
            owner: Authenticated application identity, independent of visualizer client IDs.
            command: JSON-compatible gesture, including a unique ``command_id``.

        Returns:
            Future containing the adapter result and the activation time, in nanoseconds, as the decimal string
            ``activation_time_ns``.

        Raises:
            ValueError: ``owner`` is empty, the ``command_id`` is not a nonempty string, the command contains a
                non-finite number, or the queue rejects the command; for example, the application host's queue
                rejects empty or duplicate ``columns``, an identifier that is too long, a ``command_id`` reused
                with a different command, or too many pending commands.
            TypeError: ``owner`` is not a string, ``command`` is not a mapping, or the command contains a value that
                is not JSON-serializable.

        Example:

            .. code-block:: python

                receipt = commands.submit("client", command)
        """
        if not isinstance(owner, str):
            raise TypeError(f"Owner must be a string, got {type(owner).__name__}")
        if not isinstance(command, Mapping):
            raise TypeError(f"The command must be a mapping, got {type(command).__name__}")
        # JSON encodes only dicts, so a read-only mapping is copied first.
        command = dict(command)
        identifier = command.get("command_id")
        if not owner or not isinstance(identifier, str) or not identifier:
            raise ValueError(f"Owner and command_id must be nonempty strings, got {owner!r} and {identifier!r}")
        signature = json.dumps(command, sort_keys=True, allow_nan=False)
        snapshot = json.loads(signature)

        def apply(view: ActivationView) -> dict[str, Any]:
            return {**self._apply(owner, snapshot, view), "activation_time_ns": str(view.current_time)}

        return self._worker.submit_command(
            json.dumps([owner, identifier]),
            signature,
            self._columns,
            apply,
            fail_closed=False,
            capture_result=True,
            validate=self._validate,
        )

    def status(self, owner: str, identifier: str) -> dict[str, Any]:
        """Read a receipt belonging to the authenticated owner.

        Args:
            owner: Authenticated application identity.
            identifier: Submitted command identifier.

        Returns:
            Command state and result, or an ``"unknown"`` state for a command this owner never submitted.

        Example:

            .. code-block:: python

                print(commands.status("client", "1")["state"])
        """
        return self._worker.ledger.status(json.dumps([owner, identifier]))
