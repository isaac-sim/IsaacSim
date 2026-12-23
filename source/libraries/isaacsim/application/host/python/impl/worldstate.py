# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""OV Sim Data operations over a world held at an execution boundary."""

from __future__ import annotations

from http import HTTPStatus
from typing import TYPE_CHECKING, Any

from isaacsim.application.host.impl.stage_access import TEXT_TYPES, InternedText, is_text
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.application.host.impl.worldstate_codec import encode_as, parse_read, parse_watermark, stored_kind
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.profiling import ovpc

if TYPE_CHECKING:
    from isaacsim.application.host.impl.world_reader import WorldReader

__all__ = ["WORLD_STATE_SCHEMA_VERSION", "WorldState", "native_error"]

#: Version of the OV Sim Data schema that World State routes serve, advertised as ``data_api.schema_version``.
WORLD_STATE_SCHEMA_VERSION = "5.0.0"


def native_error(error: StatusError) -> ServiceError:
    """Map a native failure to a standard HTTP error.

    Args:
        error: Native status exception to translate.

    Returns:
        Service error with the corresponding HTTP status, code, and message.
        Unmapped native codes become INTERNAL errors.

    Example:

        .. code-block:: python

            try:
                world.local_context.read(["/World/Cube"], "size")
            except StatusError as error:
                raise native_error(error) from error
    """
    codes = {
        StatusCode.INVALID_ARGUMENT: (HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT"),
        StatusCode.OUT_OF_RANGE: (HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE, "OUT_OF_RANGE"),
        StatusCode.NOT_SUPPORTED: (HTTPStatus.NOT_IMPLEMENTED, "NOT_SUPPORTED"),
        StatusCode.PRECONDITION_FAILED: (HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED"),
        StatusCode.NOT_FOUND: (HTTPStatus.NOT_FOUND, "NOT_FOUND"),
    }
    # A path-list read of a missing prim or value is INVALID_ARGUMENT natively; the HTTP API keeps answering 404.
    absent = error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details
    status, code = (
        (HTTPStatus.NOT_FOUND, "NOT_FOUND")
        if absent
        else codes.get(error.code, (HTTPStatus.INTERNAL_SERVER_ERROR, "INTERNAL"))
    )
    return ServiceError(status, code, str(error))


class WorldState:
    """Adapt the native latest-value store to typed HTTP requests.

    Args:
        world: World held by the caller's ``data_access`` context, or another reader of a context.

    Example:

        .. code-block:: python

            with host.simulation.data_access() as world:
                watermark = WorldState(world).read_simulation_time({})
    """

    def __init__(self, world: WorldReader) -> None:
        self.world = world

    def read_simulation_time(self, body: dict) -> dict:
        """Read the globally sealed data time.

        Args:
            body: Request object with an optional empty ``attributes`` list.

        Returns:
            The confirmed owner time in nanoseconds under ``simulation_time_ns``.

        Raises:
            ServiceError: The request is malformed or asks for unsupported per-attribute watermarks.

        Example:

            .. code-block:: python

                watermark = adapter.read_simulation_time({})
                at = watermark["simulation_time_ns"]
        """  # noqa: DOC501
        parse_watermark(body)
        return {"simulation_time_ns": self.world.current_time}

    def _clocked(self) -> bool:
        """Whether the world's simulation has a clock, so publication times are in the requested time domain.

        Returns:
            True when the world's simulation reports a current time, as a simulation's lifecycle does; False for a
            world without one, such as one over an authoring context.
        """
        return getattr(getattr(self.world, "simulation", None), "current_time", None) is not None

    def _timed(self, data: Any) -> bool:
        """Whether reads of a source are made at the requested time rather than at its latest values.

        Args:
            data: The world's published reader.

        Returns:
            True when the world has a clock and the reader reports publication times through ``read_typed`` or
            ``read_with_timestamps``; such a reader also accepts ``time=`` in ``read``. A reader with only
            ``read(paths, name)`` is read at its latest values.
        """
        return self._clocked() and (hasattr(data, "read_typed") or hasattr(data, "read_with_timestamps"))

    def _read(self, path: str, name: str, at: int) -> tuple[Any, int, str | None] | None:
        """Read one attribute and its publication time, omitting absent values.

        Args:
            path: Absolute prim path.
            name: Attribute to read.
            at: Requested owner time in nanoseconds.

        Returns:
            Native values, the publication time of the prim's own value or a later bound for a value older than the
            native change history, and the stored type a typed read names (None where the source names none); or
            None for an absent prim or value. The values come from the world's published
            World State, and the clock from its simulation's lifecycle, chosen independently. A world without a
            simulation clock, such as one over an authoring context, or a source that cannot report publication
            times, such as a simulation view or a reader without ``read_with_timestamps`` or ``read_typed``, is read at
            its latest values, reported at ``at``.

        Raises:
            ServiceError: The native read fails for a reason other than an absent value.
        """  # noqa: DOC501
        data = self.world.published
        typed = getattr(data, "read_typed", None)
        try:
            if self._timed(data):
                try:
                    if typed is not None:
                        result = typed([path], name, at, timestamps=True)
                        return result.values, result.timestamps[0], result.type_name
                    values, times = data.read_with_timestamps([path], name, time=at)
                    return values, times[0], None
                except StatusError as error:
                    if error.code != StatusCode.NOT_SUPPORTED:
                        raise
            if typed is not None:
                result = typed([path], name)
                return result.values, at, result.type_name
            return data.read([path], name), at, None
        except StatusError as error:
            # Projection omits absent values; it does not insert null rows.
            if error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details:
                return None
            raise native_error(error) from error

    def _has(self, path: str, name: str, at: int) -> bool:
        """Check whether a prim holds a value of an attribute, without its publication time.

        Args:
            path: Absolute prim path.
            name: Attribute to check.
            at: Requested owner time in nanoseconds.

        Returns:
            True when the prim holds a value, as :meth:`_read` would read it.

        Raises:
            ServiceError: The native read fails for a reason other than an absent value.
        """  # noqa: DOC501
        data = self.world.published
        try:
            if self._timed(data):
                try:
                    data.read([path], name, time=at)
                    return True
                except StatusError as error:
                    if error.code != StatusCode.NOT_SUPPORTED:
                        raise
            data.read([path], name)
            return True
        except StatusError as error:
            if error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details:
                return False
            raise native_error(error) from error

    def _paths(self, selected: list[str] | None, required: list[str], at: int) -> list[str]:
        """Select prim paths matching the request's validated predicates.

        Args:
            selected: Paths of the ``usd-path IN`` predicates, or None for every prim.
            required: Attributes of the ``HAS`` predicates.
            at: Owner time in nanoseconds used for attribute and hierarchy reads.

        Returns:
            Matching paths. Without an explicit path predicate, search all prims below the pseudo-root.

        Raises:
            ServiceError: A required data read fails.
        """  # noqa: DOC502
        if selected is None:
            selected, pending, seen = [], ["/"], set()
            while pending:
                path = pending.pop()
                if path in seen:
                    continue
                seen.add(path)
                if path != "/":
                    selected.append(path)
                children = self._read(path, "usd-children", at)
                if children:
                    pending.extend(children[0][0])
        return [path for path in selected if all(self._has(path, name, at) for name in required)]

    @ovpc.profile(name="WorldState.read", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
    def read(self, body: dict) -> dict:
        """Read projected columns with their native publication timestamps.

        Args:
            body: Request containing a ``read`` object with an optional simulation time range,
                selected attribute names, and optional filter predicates.

        Returns:
            Typed columns under ``result_sets``, grouped by prim and publication time. This reader serves the
            embedded Viewer; a run-owning host serves its reads through ``ServedReads``. Each value's packed type
            is the declared type, else the type the source's typed read names, else the value's layout.
            Absent attribute values, and values JSON cannot represent, are omitted. Declared text the runtime holds
            as interned identifiers is resolved in the runtime stage. Results are complete without an iterator.

        Raises:
            ServiceError: The request is malformed, uses an unsupported capability,
                requests unavailable history or unsealed time, or cannot be read or encoded.

        Example:

            .. code-block:: python

                at = adapter.read_simulation_time({})["simulation_time_ns"]
                result = adapter.read({"read": {
                    "select": ["usd-path", "usd-prim-type"],
                    "simulation_time_range": {"simulation_time_ns": at},
                }})
        """  # noqa: DOC501
        request = parse_read(body, self.world.current_time)
        names, at, start = request.names, request.at, request.start
        paths = self._paths(request.paths, request.has, at)
        result_sets = []
        with InternedText(getattr(self.world, "local_context", None)) as decoder:
            for path in paths:
                metadata = self.world.authoring.attributes(path) if self.world.authoring else {}
                grouped: dict[int, tuple[list, list]] = {}
                for name in names:
                    if name == "usd-path":
                        continue
                    result = self._read(path, name, at)
                    if result is None:
                        continue
                    values, written, type_name = result
                    if start is not None and written < start:
                        continue
                    declared = metadata.get(name, {}).get("type_name")
                    if (declared or "").removesuffix("[]") in TEXT_TYPES and not (
                        isinstance(values, list) and all(is_text(row) for row in values)
                    ):
                        # The runtime holds this text as identifiers interned in its stage.
                        text = decoder.decode(values, declared)
                        if text is None:
                            continue
                        values = [text]
                    try:
                        kind = stored_kind(name, declared=declared, typed=type_name, sample=values)
                        column = encode_as(kind, values)
                    except ServiceError as error:
                        if error.code != "NOT_SUPPORTED":
                            raise
                        # A value JSON cannot represent is left out like an absent one, keeping the prim's other values.
                        continue
                    attributes, columns = grouped.setdefault(written, ([], []))
                    attributes.append(name)
                    columns.append(column)
                if "usd-path" in names:
                    if not grouped and self._read(path, "usd-children", at) is not None:
                        grouped[at] = ([], [])
                    for attributes, columns in grouped.values():
                        attributes.insert(0, "usd-path")
                        columns.insert(0, {"packed_string": {"values": [path]}})
                for written, (attributes, columns) in grouped.items():
                    result_sets.append(
                        {
                            "simulation_time_ns": written,
                            "attributes": attributes,
                            "columns": columns,
                        }
                    )
        return request.response(result_sets)
