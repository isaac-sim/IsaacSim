# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read response types and operands for the supported read filters."""

from typing import Any

import numpy as np
import pytest
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.application.host.impl.worldstate_codec import (
    column_kind,
    encode_as,
    filter_values,
    parse_read,
    parse_watermark,
    stored_kind,
    strings,
    timestamp,
)


def encode(name: str, values: Any, declared: str | None = None) -> dict:
    """Encode rows with the type the declaration or the rows' layout names, as a read without a stored type does."""
    return encode_as(column_kind(name, values, declared), values)


@pytest.mark.parametrize(
    ("declared", "values", "expected"),
    [
        ("bool", np.array([True]), {"packed_bool": {"values": [True]}}),
        ("int64", np.array([-(2**63)], dtype=np.int64), {"packed_int64": {"values": [-(2**63)]}}),
        ("uint64", np.array([2**64 - 1], dtype=np.uint64), {"packed_uint64": {"values": [2**64 - 1]}}),
        ("half", np.array([1, -2], dtype=np.float16), {"packed_half": {"values": [0x3C00, 0xC000]}}),
        ("double", np.array([1.25]), {"packed_double": {"values": [1.25]}}),
        ("float[]", np.array([[1, 2, 3]], dtype=np.float32), {"packed_float_array": {"values": [[1, 2, 3]]}}),
        ("double3", np.array([[1, 2, 3]], dtype=np.float64), {"packed_double3": {"values": [[1, 2, 3]]}}),
        ("color3f", np.array([[1, 0, 0]], dtype=np.float32), {"packed_float3": {"values": [[1, 0, 0]]}}),
        ("quatd", np.array([[1, 0, 0, 0]], dtype=np.float64), {"packed_quatd": {"values": [[1, 0, 0, 0]]}}),
        ("matrix2d", np.eye(2)[None], {"packed_matrix2d": {"values": [[1, 0, 0, 1]]}}),
        ("string", ['quoted " text'], {"packed_string": {"values": ['quoted " text']}}),
        ("token[]", [["a", "b"], []], {"packed_token_array": {"values": [["a", "b"], []]}}),
        ("color3h", np.array([[1, 0, 0]], dtype=np.float16), {"packed_half3": {"values": [[0x3C00, 0, 0]]}}),
        ("timecode", np.array([2.5]), {"packed_timecode": {"values": [2.5]}}),
        ("frame4d", np.eye(4)[None], {"packed_matrix4d": {"values": [np.eye(4).ravel().tolist()]}}),
        ("frame4d[]", np.eye(4)[None, None], {"packed_matrix4d_array": {"values": [[np.eye(4).ravel().tolist()]]}}),
        ("pathExpression", ["/World/*"], {"packed_string": {"values": ["/World/*"]}}),
    ],
)
def test_read_columns_preserve_types(declared: str, values: Any, expected: dict) -> None:
    """Preserve integer precision, half bits, and array versus vector layouts on the wire.

    Args:
        declared: USD attribute type name.
        values: Native rows to encode.
        expected: Expected typed JSON column.
    """
    assert encode("custom", values, declared) == expected


@pytest.mark.parametrize(
    ("declared", "values"),
    [("string", np.array([[4294968116]], dtype=np.uint64)), ("string[]", [[1, 2]]), ("token", [None])],
)
def test_text_columns_without_text_are_rejected(declared: str, values: Any) -> None:
    """Report text columns holding other values as unsupported instead of failing JSON serialization.

    Args:
        declared: USD text type name.
        values: Native rows that are not text, such as interned identifiers.
    """
    with pytest.raises(ServiceError) as error:
        encode("custom", values, declared)
    assert error.value.code == "NOT_SUPPORTED"


@pytest.mark.parametrize(("declared", "values"), [("uint64", ["robot"]), ("uint64[]", [["a", "bb"]]), ("float", [""])])
def test_numeric_columns_without_numbers_are_rejected(declared: str, values: Any) -> None:
    """Report numeric columns holding text, such as a declared string name read as text, as unsupported.

    Args:
        declared: USD numeric type name.
        values: Native rows that are text.
    """
    with pytest.raises(ServiceError) as error:
        encode("isaac:version", values, declared)
    assert error.value.code == "NOT_SUPPORTED"


@pytest.mark.parametrize("value", [float("nan"), float("inf")])
def test_nonfinite_read_values_are_rejected(value: float) -> None:
    """Reject nonfinite native float values that JSON cannot represent.

    Args:
        value: Nonfinite floating-point value.
    """
    with pytest.raises(ServiceError) as error:
        encode("custom", np.array([value]), "double")
    assert error.value.code == "NOT_SUPPORTED"


@pytest.mark.parametrize(
    "column",
    [
        {},
        {"packed_string": {"values": []}, "packed_int": {"values": []}},
        {"string": {"values": ["/A"]}},
        {"packed_string": {}},
        {"packed_string": {"values": "/A"}},
        {"packed_string": {"values": [1]}},
    ],
)
def test_malformed_filter_operands_are_rejected(column: dict) -> None:
    """Reject invalid path filter operands with a structured input error.

    Args:
        column: Malformed packed filter column.
    """
    with pytest.raises(ServiceError) as error:
        filter_values(column)
    assert error.value.code == "INVALID_ARGUMENT"


def test_filter_operands_keep_paths_and_allow_empty_has_values() -> None:
    """IN uses string paths; HAS permits an empty operand column."""
    assert filter_values({"packed_string": {"values": ["/A", "/B"]}}) == ("string", ["/A", "/B"])
    assert filter_values({"packed_double": {"values": []}}) == ("double", [])


@pytest.mark.parametrize("dimension", [2, 3, 4])
@pytest.mark.parametrize("is_array", [False, True])
@pytest.mark.parametrize("flattened", [False, True])
def test_matrix_columns_preserve_prim_rows(dimension: int, is_array: bool, flattened: bool) -> None:
    """Keep prim and array dimensions for native matrices with either component layout.

    Args:
        dimension: Number of rows and columns in each square matrix.
        is_array: Whether each prim has an array of matrices.
        flattened: Whether the native values flatten each matrix's components.
    """
    shape = (2, 3) if is_array else (2,)
    values = np.arange(np.prod(shape) * dimension * dimension, dtype=np.float64).reshape((*shape, dimension, dimension))
    expected = values.reshape((*shape, dimension * dimension))
    declared = f"matrix{dimension}d" + ("[]" if is_array else "")
    kind = declared.replace("[]", "_array")
    assert encode("xformOp:transform", expected if flattened else values, declared) == {
        f"packed_{kind}": {"values": expected.tolist()}
    }


@pytest.mark.parametrize("value", [-1, 2**63, 1.0, True, "1", None])
def test_invalid_timestamps_are_rejected(value: Any) -> None:
    """Reject booleans, floats, strings, and integers outside the nonnegative int64 range."""
    with pytest.raises(ServiceError) as error:
        timestamp(value)
    assert error.value.code == "INVALID_ARGUMENT"


def test_timestamp_accepts_int64_bounds() -> None:
    """Accept zero and the largest signed 64-bit nanosecond value unchanged."""
    assert (timestamp(0), timestamp(2**63 - 1)) == (0, 2**63 - 1)


@pytest.mark.parametrize("value", ["a", ["a", ""], ["a", 1], [None]])
def test_invalid_string_lists_are_rejected(value: Any) -> None:
    """Reject non-lists and lists containing empty or non-string elements."""
    with pytest.raises(ServiceError) as error:
        strings(value, "select")
    assert error.value.code == "INVALID_ARGUMENT"
    assert "select must be an array of nonempty strings" in error.value.message


def test_unknown_packed_layouts_are_not_supported() -> None:
    """Report a NOT_SUPPORTED error for a declared type with no packed layout."""
    with pytest.raises(ServiceError) as error:
        encode("custom", np.array([1.0]), "bogus")
    assert error.value.code == "NOT_SUPPORTED"
    assert "packed_bogus" in error.value.message


@pytest.mark.parametrize(
    ("values", "expected"),
    [
        (["a", "b"], {"packed_string": {"values": ["a", "b"]}}),
        ([], {"packed_string": {"values": []}}),
        ([["a"], []], {"packed_string_array": {"values": [["a"], []]}}),
    ],
)
def test_undeclared_text_rows_infer_string_columns(values: list, expected: dict) -> None:
    """Infer string or string-array columns from undeclared Python lists."""
    assert encode("custom", values) == expected


@pytest.mark.parametrize(
    ("values", "expected_kind"),
    [
        (np.zeros((2, 4, 4), dtype=np.float64), "packed_matrix4d"),
        (np.zeros((2, 5, 3), dtype=np.float32), "packed_float3_array"),
        (np.zeros((2, 5), dtype=np.int32), "packed_int_array"),
        (np.zeros((2, 3), dtype=np.float32), "packed_float3"),
    ],
)
def test_undeclared_numeric_shapes_infer_column_kind(values: np.ndarray, expected_kind: str) -> None:
    """Infer vector, matrix, and array column kinds from native dtype and per-prim shape."""
    column = encode("custom", values)
    assert list(column) == [expected_kind]
    assert len(column[expected_kind]["values"]) == 2


def test_unmapped_native_dtype_is_not_supported() -> None:
    """Reject native dtypes that have no JSON column type when no type is declared."""
    with pytest.raises(ServiceError) as error:
        encode("custom", np.array([1 + 2j]))
    assert error.value.code == "NOT_SUPPORTED"
    assert "complex128" in error.value.message


def test_malformed_matrix_shape_is_a_value_error() -> None:
    """Refuse native matrix rows that match neither square nor flattened component layouts."""
    with pytest.raises(ValueError, match="Unexpected native matrix shape"):
        encode("custom", np.zeros((2, 5)), "matrix4d")


def test_valid_string_lists_are_returned_unchanged() -> None:
    """Return the validated list itself, allowing an empty list."""
    names = ["usd-path", "size"]
    assert strings(names, "select") is names
    assert strings([], "select") == []


@pytest.mark.parametrize(
    ("kind", "values", "expected"),
    [
        # A direct read keeps a trailing unit axis on scalars and scalar arrays; the wire layout has none.
        ("double", np.array([[1.0]]), [1.0]),
        ("double", np.array([1.0]), [1.0]),
        ("bool", np.array([[True], [False]]), [True, False]),
        ("float_array", np.array([[[1], [2], [3]]], dtype=np.float32), [[1, 2, 3]]),
        ("float_array", np.array([[1, 2, 3]], dtype=np.float32), [[1, 2, 3]]),
        # A present empty array stays a row.
        ("float_array", np.zeros((1, 0, 1), dtype=np.float32), [[]]),
        ("float3", np.array([[1, 2, 3]], dtype=np.float32), [[1, 2, 3]]),
        ("quatf", np.array([[0, 0, 0, 1]], dtype=np.float32), [[0, 0, 0, 1]]),
        ("float3_array", np.array([[[1, 2, 3]]], dtype=np.float32), [[[1, 2, 3]]]),
        # A one-lane tuple array keeps its lane axis: only a scalar array drops it.
        ("float3_array", np.zeros((1, 1, 3), dtype=np.float32), [[[0, 0, 0]]]),
        ("matrix4d", np.eye(4)[None], [np.eye(4).ravel().tolist()]),
        ("matrix4d", np.eye(4).reshape(1, 16), [np.eye(4).ravel().tolist()]),
        ("half", np.array([[1.0]], dtype=np.float16), [0x3C00]),
        ("uint64", np.array([[2**64 - 1]], dtype=np.uint64), [2**64 - 1]),
        ("token", ["box"], ["box"]),
    ],
)
def test_encode_as_normalizes_rows_to_the_layout_of_their_kind(kind: str, values: Any, expected: list) -> None:
    """Drop the unit axis a direct read adds, keeping the prim axis, tuples and present empty arrays.

    Args:
        kind: Packed type suffix.
        values: Native rows.
        expected: Expected wire values.
    """
    assert encode_as(kind, values) == {f"packed_{kind}": {"values": expected}}


def test_encode_as_refuses_rows_json_cannot_carry() -> None:
    """A non-finite row is NOT_SUPPORTED, so a reader leaves it out."""
    with pytest.raises(ServiceError) as error:
        encode_as("float_array", np.array([[[1.0], [np.inf]]], dtype=np.float32))
    assert error.value.code == "NOT_SUPPORTED"


@pytest.mark.parametrize(
    ("body", "status"),
    [
        ({}, None),
        ({"attributes": []}, None),
        ({"attributes": ["size"]}, 501),
        ({"attributes": "size"}, 400),
        ({"attributes": [""]}, 400),
        ({"other": 1}, 400),
        ([], 400),
    ],
)
def test_watermark_requests_are_validated(body: Any, status: int | None) -> None:
    """Accept an empty watermark request, refuse per-attribute watermarks and malformed bodies.

    Args:
        body: Request body.
        status: Expected HTTP status, or None for success.
    """
    if status is None:
        parse_watermark(body)
        return
    with pytest.raises(ServiceError) as error:
        parse_watermark(body)
    assert error.value.status == status


def read_request(select: list, predicates: list | None = None) -> dict:
    """Build a read body at time 5."""
    body: dict = {"read": {"select": select, "simulation_time_range": {"simulation_time_ns": 5}}}
    if predicates is not None:
        body["read"]["filter"] = {"predicates": predicates}
    return body


@pytest.mark.parametrize(
    ("body", "status"),
    [
        (read_request(["*"]), 501),
        (read_request(["usd-path", "siz*"]), 400),
        (read_request(["size"], [{"attribute": "*", "op": "HAS"}]), 400),
        (read_request(["size"], [{"attribute": "siz*", "op": "HAS"}]), 400),
    ],
)
def test_attribute_patterns_are_refused(body: dict, status: int) -> None:
    """Refuse an all-attribute projection as unsupported and a name pattern as invalid.

    Args:
        body: Request body.
        status: Expected HTTP status.
    """
    with pytest.raises(ServiceError) as error:
        parse_read(body, 5)
    assert error.value.status == status


def test_parsed_reads_keep_order_and_intersect_paths() -> None:
    """Repeated path predicates intersect in the first one's order; HAS names and the time range are kept."""
    paths = {"packed_string": {"values": ["/B", "/A", "/C"]}}
    request = parse_read(
        read_request(
            ["usd-path", "size"],
            [
                {"attribute": "usd-path", "op": "IN", "values": paths},
                {"attribute": "usd-path", "op": "IN", "values": {"packed_string": {"values": ["/A", "/B"]}}},
                {"attribute": "size", "op": "HAS"},
            ],
        ),
        5,
    )
    assert (request.names, request.at, request.start, request.paths, request.has, request.filtered) == (
        ["usd-path", "size"],
        5,
        None,
        ["/B", "/A"],
        ["size"],
        True,
    )
    assert parse_read(read_request([]), 5).filtered is False


@pytest.mark.parametrize("size", [2, 3, 4])
def test_square_double_rows_infer_matrices_and_matrix_arrays(size: int) -> None:
    """A ``(k, k)`` double row is a matrix and an ``(m, k, k)`` row an array of them, as the runtime stores them.

    Args:
        size: Matrix dimension.
    """
    assert column_kind("custom", np.zeros((1, size, size))) == f"matrix{size}d"
    assert column_kind("custom", np.zeros((1, 2, size, size))) == f"matrix{size}d_array"
    assert column_kind("custom", np.zeros((1, 2, 2, size, size))) == "double_array"


@pytest.mark.parametrize(
    ("arguments", "kind"),
    [
        ({"declared": "string", "arm": "packed_token", "typed": "token", "sample": ["a"]}, "string"),
        ({"declared": "color3f[]", "arm": "packed_float3_array"}, "float3_array"),
        ({"arm": "packed_float_array", "typed": "float3", "sample": np.ones((1, 3), np.float32)}, "float_array"),
        ({"typed": "token", "sample": ["a"]}, "token"),
        ({"typed": "float_array", "sample": np.ones((1, 3), np.float32)}, "float_array"),
        ({"sample": np.ones((1, 3), np.float32)}, "float3"),
        ({"sample": ["a"]}, "string"),
    ],
)
def test_the_stored_kind_takes_the_first_known_type(arguments: dict, kind: str) -> None:
    """The declaration, then the server's arm, then a typed read's type, then the sample's layout.

    Args:
        arguments: ``stored_kind`` keyword arguments.
        kind: The expected kind.
    """
    assert stored_kind("custom", **arguments) == kind


def test_the_stored_kind_uses_derived_types_where_no_type_is_known() -> None:
    """A derived name keeps its known type where no type is known, as in a camera restoration's bare view read."""
    assert stored_kind("omni:xform", sample=np.eye(4).reshape(1, 16)) == "matrix4d"
    with pytest.raises(ServiceError):
        stored_kind("custom", arm="packed_bogus")
