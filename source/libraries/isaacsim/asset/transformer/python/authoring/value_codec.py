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

"""Bounded, Kit-independent parsing of editable USD values.

Adapted from NVIDIA's ``isaacsim.util.layer_stack.value_editing`` prototype,
commit 85894da8e1fca0cef92bd575b54b73455cf7fe2c (Apache-2.0). Unsupported
USD types fail explicitly instead of passing untyped Python values to USD.
"""

from __future__ import annotations

import ast
import math
import re
from typing import Any

from isaacsim.common.exceptions import IsaacSimException
from pxr import Gf, Sdf, Vt

__all__ = ["ValueEditError", "format_edit_value", "parse_path_list_text", "parse_value_text"]

MAX_TEXT_LENGTH = 4096
MAX_AST_NODES = 256
MAX_AST_DEPTH = 32
MAX_LIST_ITEMS = 128
_INTEGER_LIMITS = {
    "uchar": (0, 255),
    "int": (-(2**31), 2**31 - 1),
    "uint": (0, 2**32 - 1),
    "int64": (-(2**63), 2**63 - 1),
    "uint64": (0, 2**64 - 1),
}
_FLOAT_LIMITS = {"half": 65504.0, "float": 3.4028234663852886e38, "double": 1.7976931348623157e308}


class ValueEditError(IsaacSimException, ValueError):
    """A supplied edit cannot be parsed as the required USD value type."""


def _bounded_literal(text: str) -> Any:
    if len(text) > MAX_TEXT_LENGTH:
        raise ValueEditError(f"Edit text exceeds {MAX_TEXT_LENGTH} characters")
    try:
        tree = ast.parse(text, mode="eval")
    except (SyntaxError, ValueError) as exc:
        raise ValueEditError("Expected a Python literal") from exc
    nodes = 0
    pending = [(tree, 0)]
    while pending:
        node, depth = pending.pop()
        nodes += 1
        if nodes > MAX_AST_NODES or depth > MAX_AST_DEPTH:
            raise ValueEditError("Edit literal is too complex")
        pending.extend((child, depth + 1) for child in ast.iter_child_nodes(node))
    try:
        return ast.literal_eval(tree)
    except (ValueError, TypeError, SyntaxError, MemoryError, RecursionError) as exc:
        raise ValueEditError("Expected a Python literal") from exc


def parse_path_list_text(text: str) -> tuple[Sdf.Path, ...]:
    """Parse absolute relationship target paths without executing input.

    Args:
        text: Python list syntax or comma/whitespace-separated paths.

    Returns:
        Target paths in the supplied order.

    Raises:
        ValueEditError: For malformed, relative, or excessive paths.
    """
    raw = text.strip()
    if not raw:
        return ()
    if len(raw) > MAX_TEXT_LENGTH:
        raise ValueEditError(f"Edit text exceeds {MAX_TEXT_LENGTH} characters")
    if raw.startswith(("[", "(")):
        values = _bounded_literal(raw)
    else:
        values = [part.strip("'\"") for part in re.split(r"[,\s]+", raw) if part]
    if isinstance(values, str):
        values = [values]
    if not isinstance(values, (list, tuple)) or len(values) > MAX_LIST_ITEMS:
        raise ValueEditError(f"Expected at most {MAX_LIST_ITEMS} target paths")
    paths: list[Sdf.Path] = []
    for item in values:
        if not isinstance(item, str):
            raise ValueEditError("Relationship targets must be path strings")
        try:
            path = Sdf.Path(item)
        except Exception as exc:
            raise ValueEditError(f"Invalid target path: {item!r}") from exc
        if path.isEmpty or not path.IsAbsolutePath():
            raise ValueEditError(f"Expected an absolute target path: {item!r}")
        paths.append(path)
    return tuple(paths)


def _components(value: Any, count: int, *, integers: bool = False, limit: float = _FLOAT_LIMITS["double"]) -> tuple:
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueEditError(f"Expected {count} numeric components")
    result = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)) or (integers and not isinstance(item, int)):
            raise ValueEditError(f"Expected {count} {'integer' if integers else 'numeric'} components")
        try:
            number = int(item) if integers else float(item)
        except (OverflowError, ValueError) as exc:
            raise ValueEditError("Numeric component is out of range") from exc
        if abs(number) > limit or (not integers and not math.isfinite(number)):
            raise ValueEditError("Numeric component is out of range")
        result.append(number)
    return tuple(result)


def _matrix(value: Any, size: int) -> tuple[float, ...]:
    if isinstance(value, (list, tuple)) and len(value) == size and all(isinstance(row, (list, tuple)) for row in value):
        flat = [item for row in value for item in row]
    elif isinstance(value, (list, tuple)):
        flat = list(value)
    else:
        raise ValueEditError(f"Expected {size}x{size} matrix")
    return _components(flat, size * size)


def _convert_scalar(value: Any, type_name: Sdf.ValueTypeName) -> Any:
    names = Sdf.ValueTypeNames
    if type_name in (names.String, names.Token):
        if not isinstance(value, str):
            raise ValueEditError("Expected a string")
        return value
    if type_name == names.Asset:
        if not isinstance(value, str):
            raise ValueEditError("Expected an asset path string")
        return Sdf.AssetPath(value)
    if type_name == names.Bool:
        if not isinstance(value, bool):
            raise ValueEditError("Expected a boolean")
        return value
    integer_names = {
        names.UChar: "uchar",
        names.Int: "int",
        names.UInt: "uint",
        names.Int64: "int64",
        names.UInt64: "uint64",
    }
    if type_name in integer_names:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueEditError("Expected an integer")
        lower, upper = _INTEGER_LIMITS[integer_names[type_name]]
        if not lower <= value <= upper:
            raise ValueEditError("Integer is out of range")
        return value
    float_names = {names.Half: "half", names.Float: "float", names.Double: "double"}
    if type_name in float_names:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueEditError("Expected a number")
        try:
            number = float(value)
        except (OverflowError, ValueError) as exc:
            raise ValueEditError("Number is out of range") from exc
        if not math.isfinite(number) or abs(number) > _FLOAT_LIMITS[float_names[type_name]]:
            raise ValueEditError("Number is out of range")
        return number
    vectors: dict[Sdf.ValueTypeName, tuple[type, int, bool, float]] = {
        names.Float2: (Gf.Vec2f, 2, False, _FLOAT_LIMITS["float"]),
        names.Float3: (Gf.Vec3f, 3, False, _FLOAT_LIMITS["float"]),
        names.Float4: (Gf.Vec4f, 4, False, _FLOAT_LIMITS["float"]),
        names.Double2: (Gf.Vec2d, 2, False, _FLOAT_LIMITS["double"]),
        names.Double3: (Gf.Vec3d, 3, False, _FLOAT_LIMITS["double"]),
        names.Double4: (Gf.Vec4d, 4, False, _FLOAT_LIMITS["double"]),
        names.Int2: (Gf.Vec2i, 2, True, 2**31),
        names.Int3: (Gf.Vec3i, 3, True, 2**31),
        names.Int4: (Gf.Vec4i, 4, True, 2**31),
        names.Half2: (Gf.Vec2h, 2, False, _FLOAT_LIMITS["half"]),
        names.Half3: (Gf.Vec3h, 3, False, _FLOAT_LIMITS["half"]),
        names.Half4: (Gf.Vec4h, 4, False, _FLOAT_LIMITS["half"]),
        names.Color3f: (Gf.Vec3f, 3, False, _FLOAT_LIMITS["float"]),
        names.Color4f: (Gf.Vec4f, 4, False, _FLOAT_LIMITS["float"]),
        names.Point3f: (Gf.Vec3f, 3, False, _FLOAT_LIMITS["float"]),
        names.Vector3f: (Gf.Vec3f, 3, False, _FLOAT_LIMITS["float"]),
        names.Normal3f: (Gf.Vec3f, 3, False, _FLOAT_LIMITS["float"]),
        names.TexCoord2f: (Gf.Vec2f, 2, False, _FLOAT_LIMITS["float"]),
        names.TexCoord3f: (Gf.Vec3f, 3, False, _FLOAT_LIMITS["float"]),
    }
    if type_name in vectors:
        constructor, count, integers, limit = vectors[type_name]
        values = _components(value, count, integers=integers, limit=limit)
        if integers and any(number < -(2**31) or number > 2**31 - 1 for number in values):
            raise ValueEditError("Integer component is out of range")
        return constructor(*values)
    quaternions = {
        names.Quatf: (Gf.Quatf, Gf.Vec3f, _FLOAT_LIMITS["float"]),
        names.Quatd: (Gf.Quatd, Gf.Vec3d, _FLOAT_LIMITS["double"]),
        names.Quath: (Gf.Quath, Gf.Vec3h, _FLOAT_LIMITS["half"]),
    }
    if type_name in quaternions:
        quaternion_type, vector_type, limit = quaternions[type_name]
        real, x, y, z = _components(value, 4, limit=limit)
        return quaternion_type(real, vector_type(x, y, z))
    matrices = {
        names.Matrix2d: (Gf.Matrix2d, 2),
        names.Matrix3d: (Gf.Matrix3d, 3),
        names.Matrix4d: (Gf.Matrix4d, 4),
        names.Frame4d: (Gf.Matrix4d, 4),
    }
    if type_name in matrices:
        constructor, size = matrices[type_name]
        return constructor(*_matrix(value, size))
    raise ValueEditError(f"Unsupported USD value type: {type_name}")


def parse_value_text(text: str, type_name: Sdf.ValueTypeName) -> Any:
    """Parse a bounded Python literal into a supported USD scalar or array.

    Args:
        text: User-supplied literal or unquoted string/asset path.
        type_name: USD attribute type to validate against.

    Returns:
        Typed USD-compatible value.

    Raises:
        ValueEditError: If parsing or type conversion is unsupported.
    """
    if type_name is None:
        raise ValueEditError("Unknown USD value type")
    raw = text.strip()
    if len(raw) > MAX_TEXT_LENGTH:
        raise ValueEditError(f"Edit text exceeds {MAX_TEXT_LENGTH} characters")
    if type_name in (Sdf.ValueTypeNames.String, Sdf.ValueTypeNames.Token, Sdf.ValueTypeNames.Asset):
        value = _bounded_literal(raw) if raw.startswith(("'", '"')) else raw
    elif type_name == Sdf.ValueTypeNames.Bool and raw.lower() in ("true", "false"):
        value = raw.lower() == "true"
    elif raw:
        value = _bounded_literal(raw)
    else:
        raise ValueEditError("Empty value")
    try:
        if type_name.isArray:
            if not isinstance(value, (list, tuple)) or len(value) > MAX_LIST_ITEMS:
                raise ValueEditError(f"Expected an array with at most {MAX_LIST_ITEMS} items")
            converted = [_convert_scalar(item, type_name.scalarType) for item in value]
            array_names = {
                Sdf.ValueTypeNames.BoolArray: Vt.BoolArray,
                Sdf.ValueTypeNames.UCharArray: Vt.UCharArray,
                Sdf.ValueTypeNames.IntArray: Vt.IntArray,
                Sdf.ValueTypeNames.UIntArray: Vt.UIntArray,
                Sdf.ValueTypeNames.Int64Array: Vt.Int64Array,
                Sdf.ValueTypeNames.UInt64Array: Vt.UInt64Array,
                Sdf.ValueTypeNames.HalfArray: Vt.HalfArray,
                Sdf.ValueTypeNames.FloatArray: Vt.FloatArray,
                Sdf.ValueTypeNames.DoubleArray: Vt.DoubleArray,
                Sdf.ValueTypeNames.StringArray: Vt.StringArray,
                Sdf.ValueTypeNames.TokenArray: Vt.TokenArray,
                Sdf.ValueTypeNames.AssetArray: getattr(Vt, "AssetPathArray", None),
                Sdf.ValueTypeNames.Float2Array: Vt.Vec2fArray,
                Sdf.ValueTypeNames.Float3Array: Vt.Vec3fArray,
                Sdf.ValueTypeNames.Double3Array: Vt.Vec3dArray,
                Sdf.ValueTypeNames.QuatfArray: Vt.QuatfArray,
                Sdf.ValueTypeNames.Matrix4dArray: Vt.Matrix4dArray,
            }
            constructor = array_names.get(type_name)
            if constructor is None:
                raise ValueEditError(f"Unsupported USD array type: {type_name}")
            return constructor(converted)
        return _convert_scalar(value, type_name)
    except (OverflowError, TypeError, RuntimeError) as exc:
        raise ValueEditError(f"Value is out of range or invalid for {type_name}") from exc


def _literal_value(value: Any, type_name: Sdf.ValueTypeName) -> Any:
    names = Sdf.ValueTypeNames
    if type_name.isArray:
        if len(value) > MAX_LIST_ITEMS:
            raise ValueEditError("Array is too large for text editing")
        return [_literal_value(item, type_name.scalarType) for item in value]
    if type_name in (names.String, names.Token):
        return str(value)
    if type_name == names.Asset:
        return value.path if isinstance(value, Sdf.AssetPath) else str(value)
    if type_name in (names.Bool, names.UChar, names.Int, names.UInt, names.Int64, names.UInt64):
        return value
    if type_name in (names.Half, names.Float, names.Double):
        return float(value)
    if type_name in (names.Quatf, names.Quatd, names.Quath):
        imaginary = value.GetImaginary()
        return (float(value.GetReal()), *(float(component) for component in imaginary))
    if type_name in (names.Matrix2d, names.Matrix3d, names.Matrix4d, names.Frame4d):
        return [[float(component) for component in row] for row in value]
    try:
        return tuple(value)
    except TypeError as exc:
        raise ValueEditError(f"Unsupported USD value type: {type_name}") from exc


def format_edit_value(value: Any, type_name: Sdf.ValueTypeName) -> str:
    """Format a supported USD value as typed text that ``parse_value_text`` accepts.

    Args:
        value: Resolved USD value.
        type_name: USD attribute type.

    Returns:
        Bounded editor text that parses back to the same typed value.

    Raises:
        ValueEditError: If this value or type has no safe text representation.
    """
    if value is None or type_name is None:
        raise ValueEditError("No editable value is available")
    literal = repr(_literal_value(value, type_name))
    if len(literal) > MAX_TEXT_LENGTH:
        raise ValueEditError("Value is too large for text editing")
    parsed = parse_value_text(literal, type_name)
    if parsed != value:
        raise ValueEditError(f"Value cannot round-trip through typed text: {type_name}")
    return literal
