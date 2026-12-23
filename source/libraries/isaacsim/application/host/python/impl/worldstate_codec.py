# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Typed OV Sim Data JSON columns at the application transport boundary."""

from __future__ import annotations

import re
from dataclasses import dataclass
from http import HTTPStatus
from typing import Any

import numpy as np
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.common.profiling import ovpc

__all__ = [
    "ReadRequest",
    "column_kind",
    "decode",
    "encode_as",
    "filter_values",
    "invalid",
    "object_fields",
    "parse_read",
    "parse_watermark",
    "stored_kind",
    "strings",
    "timestamp",
    "unsupported",
]

_DTYPES = {
    "bool": "bool",
    "uchar": "uint8",
    "int": "int32",
    "uint": "uint32",
    "int64": "int64",
    "uint64": "uint64",
    "half": "float16",
    "float": "float32",
    "double": "float64",
    "timecode": "float64",
}
_TEXT = {"string", "token", "asset"}
_DERIVED_TYPES = {
    "usd-path": "string",
    "usd-children": "string[]",
    "usd-prim-type": "token",
    "usd-schemas": "token[]",
    "xformOpOrder": "token[]",
    "visibility": "token",
    "purpose": "token",
    "omni:xform": "matrix4d",
    "omni:fabric:worldMatrix": "matrix4d",
}


def invalid(message: str) -> ServiceError:
    """Construct a standard validation error.

    Args:
        message: Explanation of the invalid request.

    Returns:
        An INVALID_ARGUMENT service error with HTTP status 400.

    Example:

        .. code-block:: python

            raise invalid("A read object is required")
    """
    return ServiceError(HTTPStatus.BAD_REQUEST, "INVALID_ARGUMENT", message)


def unsupported(message: str) -> ServiceError:
    """Construct a standard unsupported-capability error.

    Args:
        message: Explanation of the unavailable capability.

    Returns:
        A NOT_SUPPORTED service error with HTTP status 501.

    Example:

        .. code-block:: python

            raise unsupported("Per-attribute watermarks are unavailable")
    """
    return ServiceError(HTTPStatus.NOT_IMPLEMENTED, "NOT_SUPPORTED", message)


def object_fields(value: Any, allowed: set[str], required: set[str] = frozenset()) -> dict:
    """Check object fields before interpreting a request.

    Args:
        value: Decoded JSON value to validate.
        allowed: Field names the object may contain.
        required: Field names the object must contain.

    Returns:
        The original dictionary after validating its keys.

    Raises:
        ServiceError: The value is not an object, lacks a required field, or contains an unknown field.

    Example:

        .. code-block:: python

            request = object_fields({"read": {}}, {"read"}, {"read"})
    """  # noqa: DOC501
    if not isinstance(value, dict) or not required <= value.keys() or value.keys() - allowed:
        raise invalid(f"Expected an object with fields {sorted(allowed)}; required: {sorted(required)}")
    return value


def timestamp(value: Any) -> int:
    """Validate an exact, nonnegative signed 64-bit timestamp.

    Args:
        value: Decoded timestamp in nanoseconds. Booleans and floating-point values are rejected.

    Returns:
        The validated integer timestamp.

    Raises:
        ServiceError: The value is not an integer in the nonnegative int64 range.

    Example:

        .. code-block:: python

            at = timestamp(1_000_000_000)
    """  # noqa: DOC501
    if type(value) is not int or not 0 <= value < 2**63:
        raise invalid("simulation_time_ns must be a nonnegative int64")
    return value


def strings(value: Any, label: str) -> list[str]:
    """Validate a list of nonempty strings.

    Args:
        value: Decoded JSON array to validate; an empty array is allowed.
        label: Field description included in validation errors.

    Returns:
        The original list after validating its elements.

    Raises:
        ServiceError: The value is not a list or contains an empty string or non-string element.

    Example:

        .. code-block:: python

            names = strings(["usd-path", "visibility"], "select")
    """  # noqa: DOC501
    if not isinstance(value, list) or any(not isinstance(item, str) or not item for item in value):
        raise invalid(f"{label} must be an array of nonempty strings")
    return value


def _layout(kind: str) -> tuple[str, tuple[int, ...], bool]:
    """Describe a supported packed column's element layout.

    Args:
        kind: Column type suffix without the ``packed_`` prefix.

    Returns:
        Scalar base type, component shape, and whether each prim's value is an array.
        Matrix components use a flattened shape.

    Raises:
        ServiceError: The column type is unsupported.
    """  # noqa: DOC501
    array = kind.endswith("_array")
    base = kind.removesuffix("_array")
    if base in _DTYPES or base in _TEXT:
        return base, (), array
    if match := re.fullmatch(r"(half|float|double|int)([234])", base):
        return match[1], (int(match[2]),), array
    if match := re.fullmatch(r"quat([hfd])", base):
        return {"h": "half", "f": "float", "d": "double"}[match[1]], (4,), array
    if match := re.fullmatch(r"matrix([234])d", base):
        return "double", (int(match[1]) ** 2,), array
    raise unsupported(f"The native runtime cannot represent packed_{kind}")


def filter_values(column: Any) -> tuple[str, list]:
    """Read operands from a packed filter column.

    Args:
        column: Object containing one ``packed_*`` field with a ``values`` array.

    Returns:
        The packed type suffix and operand list. String operands are type-checked;
        other supported layouts retain their decoded JSON operands without numeric conversion.

    Raises:
        ServiceError: The column is malformed, its type is unsupported, or a string operand is not text.

    Example:

        .. code-block:: python

            kind, paths = filter_values({"packed_string": {"values": ["/World/Cube"]}})
    """  # noqa: DOC501
    if not isinstance(column, dict) or len(column) != 1:
        raise invalid("A value column must contain exactly one packed_* field")
    field, payload = next(iter(column.items()))
    if not field.startswith("packed_"):
        raise invalid("Expected a packed_* value column")
    kind = field[7:]
    _layout(kind)
    values = object_fields(payload, {"values"}, {"values"})["values"]
    if not isinstance(values, list):
        raise invalid("Filter values must be an array")
    if kind == "string" and any(not isinstance(value, str) for value in values):
        raise invalid("Text columns require string values")
    return kind, values


def column_kind(name: str, values: Any, declared: str | None = None) -> str:
    """Infer a packed type from metadata and storage without inspecting numeric values.

    Args:
        name: Attribute name used for known runtime types.
        values: Native rows, used only for storage dtype and shape.
        declared: Optional USD type name.

    Returns:
        Packed type suffix.

    Raises:
        ServiceError: The storage type has no supported packed representation.

    Example:

        .. code-block:: python

            kind = column_kind("size", np.array([np.nan]), "double")
            assert kind == "double"
    """  # noqa: DOC501
    declared = declared or _DERIVED_TYPES.get(name)
    if declared:
        kind = declared.replace("[]", "_array")
        # Roles travel as their underlying type, and path expressions as strings.
        match = re.fullmatch(r"(?:point|normal|vector|color|texCoord)([234])([hfd])(_array)?", kind)
        if match:
            kind = {"h": "half", "f": "float", "d": "double"}[match[2]] + match[1] + (match[3] or "")
        elif match := re.fullmatch(r"(frame4d|pathExpression)(_array)?", kind):
            kind = {"frame4d": "matrix4d", "pathExpression": "string"}[match[1]] + (match[2] or "")
    elif isinstance(values, list) and (not values or isinstance(values[0], (str, list))):
        kind = "string_array" if values and isinstance(values[0], list) else "string"
    else:
        numeric = np.asarray(values.numpy() if hasattr(values, "numpy") else values)
        kind = next(
            (key for key, dtype in _DTYPES.items() if np.dtype(dtype) == numeric.dtype),
            None,
        )
        if kind is None:
            raise unsupported(f"No JSON column type for {numeric.dtype}")
        shape = numeric.shape[1:]
        if shape[-2:] in ((2, 2), (3, 3), (4, 4)) and len(shape) <= 3 and kind == "double":
            kind = f"matrix{shape[-1]}d" + ("_array" if len(shape) == 3 else "")
        elif len(shape) == 1 and shape[0] in (2, 3, 4) and kind in {"int", "half", "float", "double"}:
            kind += str(shape[0])
        elif len(shape) == 2 and shape[-1] in (2, 3, 4) and kind in {"int", "half", "float", "double"}:
            kind += str(shape[-1]) + "_array"
        elif shape:
            kind += "_array"
    _layout(kind)
    return kind


def stored_kind(
    name: str, *, declared: str | None = None, arm: str | None = None, typed: str | None = None, sample: Any = None
) -> str:
    """Name the packed type of a stored value: reads report it, and writes must carry it.

    The first known type wins: the authoring declaration, then the server's wire arm, then the type a typed read
    reports, then :func:`column_kind`'s inference from the sample. A string the runtime names ``token`` keeps its
    declared ``string``, so a token write cannot replace it.

    Args:
        name: Attribute name.
        declared: USD type name the authoring layer declares, or None.
        arm: The server's wire arm, such as ``"packed_float3"``, or None.
        typed: Type name a typed read reports, or None.
        sample: Native rows, used when no type is known.

    Returns:
        Packed type suffix.

    Raises:
        ServiceError: The type has no supported packed representation.

    Example:

        .. code-block:: python

            assert stored_kind("arr3", arm="packed_float_array", sample=np.ones((1, 3), np.float32)) == "float_array"
    """  # noqa: DOC502
    if declared:
        return column_kind(name, sample, declared)
    if arm:
        kind = arm.removeprefix("packed_")
        _layout(kind)
        return kind
    return column_kind(name, sample, typed)


@dataclass(frozen=True)
class ReadRequest:
    """A World State read request that passed validation."""

    #: Selected attribute names, in request order, ``usd-path`` included when selected.
    names: list[str]
    #: End of the requested time range, owner nanoseconds.
    at: int
    #: Start of the requested time range, owner nanoseconds, or None.
    start: int | None
    #: Prims named by the ``usd-path IN`` predicates, intersected in order, or None for every prim.
    paths: list[str] | None
    #: Attributes a prim must have, one per ``HAS`` predicate.
    has: list[str]
    #: Whether the request has any predicate.
    filtered: bool
    #: Whether the host selected the end time while holding the read boundary.
    latest: bool

    def response(self, sets: list) -> dict:
        """Return result sets and, for an unbounded read, the time the host selected.

        Args:
            sets: Encoded result sets.

        Returns:
            The response body for this read.
        """
        return {"result_sets": sets, "read_watermark_ns": self.at} if self.latest else {"result_sets": sets}


def parse_watermark(body: Any) -> None:
    """Validate a ``read-simulation-time`` request body.

    Args:
        body: Request object with an optional empty ``attributes`` list.

    Raises:
        ServiceError: The body is malformed (400) or asks for per-attribute watermarks (501).

    Example:

        .. code-block:: python

            parse_watermark({})
    """  # noqa: DOC501
    object_fields(body, {"attributes"})
    if strings(body.get("attributes", []), "attributes"):
        raise unsupported("Per-attribute watermarks are unavailable")


def _wildcard(name: str, label: str) -> None:
    """Refuse an attribute name pattern, as the native read does.

    Args:
        name: Attribute name of the request.
        label: Where the request names it, for the message.

    Raises:
        ServiceError: The name contains ``*`` (400).
    """  # noqa: DOC501
    if "*" in name:
        raise invalid(f"{label} {name!r} is a pattern; name attributes exactly")


def parse_read(body: Any, watermark: int) -> ReadRequest:
    """Validate a ``read`` request body before any data is read.

    Args:
        body: Request containing a ``read`` object with an optional simulation time range, selected attribute names, and
            optional ``usd-path IN`` and ``HAS`` predicates.
        watermark: The latest readable owner time in nanoseconds.

    Returns:
        The validated request.

    Raises:
        ServiceError: The request is malformed, uses an unsupported capability, asks for a time after the watermark
            (412) or for history before it (416). Which status a request with several errors gets is unspecified.

    Example:

        .. code-block:: python

            request = parse_read({"read": {"select": ["size"], "simulation_time_range": {"simulation_time_ns": 0}}}, 0)
    """  # noqa: DOC501
    object_fields(body, {"read", "iterator"})
    if len(body) != 1:
        raise invalid("Specify exactly one of read or iterator")
    if "iterator" in body:
        raise invalid("This server returns complete responses and has no outstanding iterators")
    request = object_fields(
        body["read"],
        {"select", "filter", "simulation_time_range", "coalesce_deltas"},
    )
    names = strings(request.get("select", []), "select")
    if len(names) != len(set(names)):
        raise invalid("select must not contain duplicates")
    if "*" in names:
        raise unsupported("All-attribute projections are unavailable; select attributes by name")
    for name in names:
        _wildcard(name, "select name")
    if type(request.get("coalesce_deltas", False)) is not bool:
        raise invalid("coalesce_deltas must be a boolean")
    if request.get("coalesce_deltas"):
        raise unsupported("Delta coalescing is unavailable")
    time_range = object_fields(
        request.get("simulation_time_range", {}),
        {"simulation_time_ns", "start_simulation_time_ns"},
    )
    latest = "simulation_time_ns" not in time_range
    at = watermark if latest else timestamp(time_range["simulation_time_ns"])
    if at > watermark:
        raise ServiceError(
            HTTPStatus.PRECONDITION_FAILED, "PRECONDITION_FAILED", "The requested time has not been sealed"
        )
    start = None
    if "start_simulation_time_ns" in time_range:
        start = timestamp(time_range["start_simulation_time_ns"])
        if start > at:
            raise invalid("The start time must not exceed the end time")
        # OVStage currently keeps one version. It cannot promise a complete delta history.
        if start < watermark:
            raise ServiceError(
                HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE,
                "OUT_OF_RANGE",
                "Delta history is not retained by this runtime",
            )
    predicates = object_fields(request.get("filter", {}), {"predicates"}).get("predicates", [])
    if not isinstance(predicates, list):
        raise invalid("filter.predicates must be an array")
    selected = None
    required = []
    for predicate in predicates:
        object_fields(predicate, {"attribute", "op", "values", "negate"}, {"attribute", "op"})
        name, op = predicate["attribute"], predicate["op"]
        strings([name], "predicate attribute")
        strings([op], "filter operation")
        if type(predicate.get("negate", False)) is not bool:
            raise invalid("negate must be a boolean")
        if predicate.get("negate"):
            raise unsupported("Negated predicates are unavailable")
        if op == "HAS":
            if "values" in predicate and len(filter_values(predicate["values"])[1]):
                raise invalid("HAS does not accept operands")
            _wildcard(name, "HAS attribute")
            required.append(name)
        elif op == "IN" and name == "usd-path":
            kind, values = filter_values(predicate.get("values"))
            if kind != "string" or not values or any(not path.startswith("/") for path in values):
                raise invalid("usd-path IN requires absolute paths in packed_string")
            selected = list(dict.fromkeys(values)) if selected is None else [p for p in selected if p in values]
        elif op not in {"IN", "CONTAINS", "PREFIX", "LT", "LE", "GT", "GE"}:
            raise invalid("Unknown filter operation")
        else:
            raise unsupported("Only HAS and usd-path IN filters are supported")
    return ReadRequest(list(names), at, start, selected, required, bool(predicates), latest)


@ovpc.profile(
    name="worldstate_codec.encode_as", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
)
def encode_as(kind: str, values: Any) -> dict:
    """Encode native attribute rows as a JSON column of a packed type already decided.

    Args:
        kind: Packed type suffix without the ``packed_`` prefix.
        values: Native rows with the prim axis first: a NumPy or Warp array, or a list of text rows. A trailing unit
            axis the type's layout does not have, as a direct read gives scalars and scalar arrays, is dropped.

    Returns:
        A single ``packed_*`` field containing row-aligned values: scalars as ``(n,)``, tuples as ``(n, k)``, matrices
        flattened as ``(n, k * k)``, and arrays as ``(n, m)`` or ``(n, m, k)``. Half-precision values use their unsigned
        16-bit representation.

    Raises:
        ServiceError: The type is unsupported, a text column holds values other than text, a numeric column holds
            values other than numbers, or non-finite floating-point values cannot be encoded.
        TypeError: Numeric values cannot be converted to an array of the required type.
        ValueError: Numeric values cannot be converted or reshaped for the type's layout.

    Example:

        .. code-block:: python

            column = encode_as("double", np.array([[1.0]]))
            assert column == {"packed_double": {"values": [1.0]}}
    """  # noqa: DOC501
    base, shape, array = _layout(kind)
    if base in _TEXT:
        rows = values
        if not isinstance(rows, list) or not all(
            isinstance(row, list) and all(isinstance(item, str) for item in row) if array else isinstance(row, str)
            for row in rows
        ):
            raise unsupported(f"The native runtime returned no text for packed_{kind}")
    else:
        numeric = np.asarray(values.numpy() if hasattr(values, "numpy") else values)
        if numeric.dtype.kind not in "biuf":
            raise unsupported(f"The native runtime returned no numbers for packed_{kind}")
        if kind.startswith("matrix"):
            dimension = int(kind[len("matrix")])
            if numeric.shape[-2:] == (dimension, dimension):
                numeric = numeric.reshape((*numeric.shape[:-2], dimension * dimension))
            elif not numeric.ndim or numeric.shape[-1] != dimension * dimension:
                raise ValueError(f"Unexpected native matrix shape {numeric.shape} for {kind}")
        elif numeric.ndim == 2 + array + len(shape) and numeric.shape[-1] == 1:
            numeric = numeric[..., 0]
        if base == "half":
            numeric = numeric.astype(np.float16, copy=False).view(np.uint16)
        elif numeric.dtype.kind == "f" and not np.isfinite(numeric).all():
            raise unsupported("Non-finite native values cannot be represented by JSON numbers")
        rows = numeric.tolist()
    return {f"packed_{kind}": {"values": rows}}


def decode(column: Any, rows: int) -> tuple[str, Any]:
    """Decode and validate a packed write column without lossy coercion.

    Args:
        column: One packed value column.
        rows: Required number of prim rows.

    Returns:
        Packed type suffix and owned native row values.

    Raises:
        ServiceError: The type, shape, range, or value is invalid or unsupported.

    Example:

        .. code-block:: python

            kind, values = decode({"packed_token": {"values": ["invisible"]}}, 1)
    """  # noqa: DOC501
    kind, values = filter_values(column)
    base, shape, array = _layout(kind)
    if len(values) != rows:
        raise invalid("Every column must have one value per key")

    def check(value: Any, dimensions: tuple[int | None, ...]) -> None:
        if dimensions:
            if not isinstance(value, list) or (dimensions[0] is not None and len(value) != dimensions[0]):
                raise invalid(f"Invalid shape for packed_{kind}")
            for element in value:
                check(element, dimensions[1:])
        elif base in _TEXT:
            if not isinstance(value, str):
                raise invalid("Text columns require strings")
        elif base == "bool":
            if type(value) is not bool:
                raise invalid("Boolean columns require booleans")
        elif base in {"uchar", "int", "uint", "int64", "uint64", "half"}:
            dtype = np.dtype("uint16" if base == "half" else _DTYPES[base])
            limits = np.iinfo(dtype)
            if type(value) is not int or not limits.min <= value <= limits.max:
                raise invalid(f"Value is outside the range of packed_{kind}")
        elif (
            type(value) not in (int, float)
            or value > float(np.finfo(_DTYPES[base]).max)
            or value < -float(np.finfo(_DTYPES[base]).max)
            or not np.isfinite(float(value))
        ):
            raise invalid("Numeric columns require finite representable numbers")

    check(values, (rows, *((None,) if array else ()), *shape))
    if base in _TEXT:
        return kind, [list(row) if array else row for row in values]
    try:
        with np.errstate(over="raise", invalid="raise"):
            result = np.asarray(values, dtype="uint16" if base == "half" else _DTYPES[base])
            if base == "half":
                result = result.view(np.float16)
            if result.dtype.kind == "f" and not np.isfinite(result).all():
                raise invalid("Numeric columns require finite representable values")
    except (ValueError, OverflowError, FloatingPointError) as error:
        raise invalid(f"Invalid rectangular packed_{kind} column") from error
    return kind, result
