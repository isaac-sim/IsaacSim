# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""OV Sim Data reads of a run-owning host, served by the world's ``SimulationServer`` in the host's own process."""

from __future__ import annotations

import time
from collections.abc import Callable
from http import HTTPStatus
from typing import Any

import numpy as np
from isaacsim.application.host.impl.stage_access import TEXT_TYPES, InternedText, is_text
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.application.host.impl.worldstate_codec import encode_as, parse_read, parse_watermark, stored_kind
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

__all__ = ["READ_DEADLINE_NS", "ServedReads"]

_LOGGER = Logger(__name__)

#: How long a read's waits for the context's lease and for its end may last, in nanoseconds.
READ_DEADLINE_NS = 2_000_000_000

_CODES = {
    StatusCode.INVALID_ARGUMENT: (HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT"),
    StatusCode.OUT_OF_RANGE: (HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE, "OUT_OF_RANGE"),
    StatusCode.PRECONDITION_FAILED: (HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED"),
    StatusCode.NOT_SUPPORTED: (HTTPStatus.NOT_IMPLEMENTED, "NOT_SUPPORTED"),
    StatusCode.NOT_FOUND: (HTTPStatus.NOT_FOUND, "NOT_FOUND"),
    StatusCode.STOPPED: (HTTPStatus.SERVICE_UNAVAILABLE, "UNAVAILABLE"),
}


def _rows(rows: Any) -> tuple[str, Any]:
    """Classify a column of the binding's read, converting numeric values once.

    Args:
        rows: The column's values: an array, text, or a list of one array per prim.

    Returns:
        ``("text", rows)``, ``("ragged", rows)`` or ``("dense", array)``.
    """
    if isinstance(rows, list):
        if all(isinstance(row, (str, list)) for row in rows):
            return "text", rows
        return "ragged", rows
    return "dense", np.asarray(rows.numpy() if hasattr(rows, "numpy") else rows)


class ServedReads:
    """Serve the World State read routes of a run-owning host through its ``SimulationServer``.

    Requests are validated with the host's rules before any call. The server's results stand, grouped per publication
    time, attribute and packed type; text the runtime holds as interned identifiers is decoded where authoring declares
    it, and a row JSON cannot represent is left out with its path.

    Args:
        world: World held by the caller's ``data_access`` context.

    Example:

        .. code-block:: python

            with host.simulation.data_access() as world:
                watermark = ServedReads(world).read_simulation_time({})
    """

    def __init__(self, world: Any) -> None:
        self.world = world

    def _call(self, call: Callable[[Any, str, int], Any], what: str) -> Any:
        """Call the world's in-process listener with one deadline, mapping its failure to an HTTP error.

        Args:
            call: Called as ``call(listener, simulation_id, deadline_ns)``.
            what: What the call reads, for the log of an unavailable read.

        Returns:
            The call's result.

        Raises:
            ServiceError: The world serves no reads, or the call failed.
        """  # noqa: DOC501
        reads = getattr(self.world, "_reads", None)
        if reads is None:
            raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "UNAVAILABLE", "This world serves no reads")
        try:
            return call(reads.listener, reads.simulation_id, time.time_ns() + READ_DEADLINE_NS)
        except StatusError as error:
            call_code = error.details.get("call_code")
            if call_code in ("DEADLINE_EXCEEDED", "CANCELLED") or error.code == StatusCode.STOPPED:
                _LOGGER.warning(f"A World State read of {what} missed its deadline or the server is stopping: {error}")
                raise ServiceError(
                    HTTPStatus.SERVICE_UNAVAILABLE,
                    "UNAVAILABLE",
                    "The read missed its deadline or the server is stopping",
                ) from error
            status, code = _CODES.get(error.code, (HTTPStatus.INTERNAL_SERVER_ERROR, "INTERNAL"))
            if error.code == StatusCode.OUT_OF_RANGE and call_code == "FAILED_PRECONDITION":
                status, code = HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED"
            raise ServiceError(status, code, str(error)) from error

    def arms(self, paths: list[str], names: list[str]) -> dict[tuple[str, str], str]:
        """Read the wire arms of the latest stored values, or none when the lookup fails.

        Args:
            paths: The prims.
            names: The attributes.

        Returns:
            ``{(path, name): arm}``, such as ``"packed_float3"``; empty when the world serves no reads or the call
            fails, so that callers fall back to the declaration and the value's own type.
        """
        try:
            return self._call(
                lambda listener, identity, deadline: listener.arms(identity, paths, names, deadline),
                f"the kinds of {len(paths)} prims and attributes {names}",
            )
        except ServiceError:
            return {}

    def read_simulation_time(self, body: dict) -> dict:
        """Read the time of the latest time step the simulation completed.

        Args:
            body: Request object with an optional empty ``attributes`` list.

        Returns:
            The owner time in nanoseconds under ``simulation_time_ns``.

        Raises:
            ServiceError: The request is malformed or asks for unsupported per-attribute watermarks; no time step is
                complete yet (416); or the read failed.

        Example:

            .. code-block:: python

                watermark = reads.read_simulation_time({})["simulation_time_ns"]
        """  # noqa: DOC502
        parse_watermark(body)
        at = self._call(
            lambda listener, identity, deadline: listener.read_simulation_time(identity, deadline),
            "the simulation time",
        )
        return {"simulation_time_ns": at}

    @ovpc.profile(name="ServedReads.read", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
    def read(self, body: dict) -> dict:
        """Read projected columns at a time through the server.

        Args:
            body: Request containing a ``read`` object with an optional simulation time range, selected attribute names, and
                optional ``usd-path IN`` and ``HAS`` predicates.

        Returns:
            Typed columns under ``result_sets``, one set per publication time, attribute and packed type, in the
            server's row order; each value's packed type is its stored type (``stored_kind``). Sets without rows
            are left out, and ``usd-path`` only when selected.

        Raises:
            ServiceError: The request is invalid or unsupported, or the server refused or did not finish the read.

        Example:

            .. code-block:: python

                at = reads.read_simulation_time({})["simulation_time_ns"]
                result = reads.read({"read": {
                    "select": ["usd-path", "usd-prim-type"],
                    "simulation_time_range": {"simulation_time_ns": at},
                }})
        """  # noqa: DOC502
        request = parse_read(body, self.world.current_time)
        if request.latest and request.at == 0:
            # The owner's initial clock reads zero even before the first seal.
            self.read_simulation_time({})
        if not request.names and not request.filtered:
            return request.response([])
        # An empty projection with predicates still has the predicates evaluated, so their refusal stands.
        select = request.names or ["usd-path"]
        sets, _ = self._call(
            lambda listener, identity, deadline: listener.read(
                identity, select, request.paths, request.has, request.at, request.start, deadline
            ),
            f"{'all' if request.paths is None else len(request.paths)} prims and attributes {select}",
        )
        if not request.names:
            return request.response([])
        with_paths = "usd-path" in request.names
        authoring = self.world.authoring
        # Only the selected names' declared types are kept, not each prim's full authoring description.
        declared_of: dict[str, dict[str, str | None]] = {}
        groups: dict[tuple[int, str, str], tuple[list[str], list[Any]]] = {}
        result_sets = []
        with InternedText(getattr(self.world, "local_context", None)) as decoder:
            for time_ns, paths, columns in sets:
                if not columns and with_paths and paths:
                    result_sets.append(
                        {
                            "simulation_time_ns": time_ns,
                            "attributes": ["usd-path"],
                            "columns": [{"packed_string": {"values": list(paths)}}],
                        }
                    )
                for name, arm, _type_name, values in columns:
                    form, values = _rows(values)
                    for index, path in enumerate(paths):
                        if form == "text":
                            row = [values[index]]
                        elif form == "ragged":
                            item = values[index]
                            row = np.asarray(item.numpy() if hasattr(item, "numpy") else item)[np.newaxis]
                        else:
                            row = values[index : index + 1]
                        if path not in declared_of:
                            described = authoring.attributes(path) if authoring else {}
                            declared_of[path] = {key: described.get(key, {}).get("type_name") for key in request.names}
                        declared = declared_of[path].get(name)
                        if (declared or "").removesuffix("[]") in TEXT_TYPES and not (
                            isinstance(row, list) and all(is_text(item) for item in row)
                        ):
                            # The runtime holds this text as identifiers interned in its stage.
                            text = decoder.decode(row, declared)
                            if text is None:
                                continue
                            row = [text]
                        try:
                            kind = stored_kind(name, declared=declared, arm=arm, sample=row)
                            column = encode_as(kind, row)
                        except ServiceError as error:
                            if error.code != "NOT_SUPPORTED":
                                raise
                            # A row JSON cannot represent is left out like an absent one, with its path.
                            continue
                        targets, encoded = groups.setdefault((time_ns, name, kind), ([], []))
                        targets.append(path)
                        encoded.append(column[f"packed_{kind}"]["values"][0])
        for (time_ns, name, kind), (targets, encoded) in groups.items():
            attributes, packed = [name], [{f"packed_{kind}": {"values": encoded}}]
            if with_paths:
                attributes.insert(0, "usd-path")
                packed.insert(0, {"packed_string": {"values": targets}})
            result_sets.append({"simulation_time_ns": time_ns, "attributes": attributes, "columns": packed})
        return request.response(result_sets)
