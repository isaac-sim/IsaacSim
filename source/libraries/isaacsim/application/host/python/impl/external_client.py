# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Untimed external writes published together by a simulation participant."""

from __future__ import annotations

import uuid
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import Future
from dataclasses import dataclass
from typing import Any

import numpy as np
from isaacsim.common.exceptions import StatusError

from .scene_commands import _CommandCapture
from .worldstate import native_error
from .worldstate_codec import invalid, stored_kind, unsupported

__all__ = ["ExternalClientParticipant", "ExternalWrite"]


@dataclass(frozen=True)
class ExternalWrite:
    """One complete attribute column in an external write batch."""

    #: Absolute prim paths, in row order.
    paths: tuple[str, ...]
    #: Attribute to update.
    attribute: str
    #: Owned native values, with one row per prim.
    values: Any
    #: Packed wire type without its prefix.
    kind: str


def validate_writes(
    view: Any, writes: Sequence[ExternalWrite], arms: Mapping[tuple[str, str], str] | None = None
) -> None:
    """Validate every existing target before staging any output.

    Args:
        view: Activation-scoped data view.
        writes: Complete batch to validate.
        arms: The server's wire arm of each ``(path, attribute)``; a target without one takes its kind from its
            value.

    Raises:
        ServiceError: A target is missing or has an incompatible type or shape.
    """  # noqa: DOC501
    for write in writes:
        for index, path in enumerate(write.paths):
            try:
                current = view.read([path], write.attribute)
            except StatusError as error:
                raise native_error(error) from error
            kind = stored_kind(write.attribute, arm=(arms or {}).get((path, write.attribute)), sample=current)
            if kind != write.kind:
                raise invalid(f"{path}.{write.attribute} requires packed_{kind}")
            if isinstance(write.values, np.ndarray):
                existing = np.asarray(current.numpy() if hasattr(current, "numpy") else current)
                if existing.size != write.values[index].size:
                    raise unsupported("Changing an attribute's shape is not supported")


class ExternalClientParticipant(_CommandCapture):
    """Publish untimed external batches at the next available activation.

    The owning ``SceneCommands`` inbox supplies shutdown, wakeup, and publication receipts.
    Overlapping columns are serialized across activations; individual requests are never coalesced.
    """

    def write(
        self,
        writes: Sequence[ExternalWrite],
        *,
        validate: Callable[[Any], None] | None = None,
        prepare: Callable[[Any, Sequence[ExternalWrite]], Callable[[], None]] | None = None,
        extra_columns: Sequence[str] = (),
        command_id: str | None = None,
        signature: str | None = None,
    ) -> Future:
        """Queue a complete batch and acknowledge it only after publication.

        Args:
            writes: Owned native columns, already decoded and checked for duplicate pairs.
            validate: Optional execution-time authorization or lifetime check.
            prepare: Validate and prepare a property transaction during activation; returns its publish callback.
            extra_columns: Derived attributes reserved by the transaction.
            command_id: Optional owner-scoped receipt identifier.
            signature: Request signature used to detect conflicting command retries.

        Returns:
            Future resolving to the chosen activation time after publication.

        Example:

            For a standalone world, advance one frame before waiting for publication.
            The receipt returns the activation time in nanoseconds.

            .. code-block:: python

                receipt = world.external_client.write([
                    ExternalWrite(("/World/Cube",), "visibility", ["invisible"], "token")
                ])
                world.step_frame()
                print(receipt.result(timeout=5))
        """
        batch = tuple(writes)
        publication = None

        def check(view: Any) -> None:
            nonlocal publication
            if validate is not None:
                validate(view)
            if prepare is None:
                validate_writes(view, batch)
            else:
                publication = prepare(view, batch)

        def stage(view: Any) -> None:
            def publish() -> None:
                for write in batch:
                    view.write(list(write.paths), write.attribute, write.values)

            if publication is None:
                publish()
            else:
                publication()

        identifier = command_id or uuid.uuid4().hex
        columns = tuple(dict.fromkeys([*(write.attribute for write in batch), *extra_columns]))
        return self._commands.submit_command(identifier, signature or identifier, columns, stage, validate=check)

    def command_status(self, command_id: str) -> dict:
        """Read an owner-scoped publication receipt.

        Args:
            command_id: Identifier prefixed with the requesting session.

        Returns:
            Pending, applied, failed, or unknown command status.
        """
        return self._commands.ledger.status(command_id)
