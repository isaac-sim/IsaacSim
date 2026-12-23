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

"""Typed, bounded authoring input tests (F06, N03, A04)."""

import unittest

from isaacsim.asset.transformer.authoring import (
    ValueEditError,
    format_edit_value,
    parse_path_list_text,
    parse_value_text,
)
from isaacsim.common.exceptions import IsaacSimException
from pxr import Gf, Sdf, Vt


class TestAuthoringCodec(unittest.TestCase):
    """Parse literal input without silent coercion or executable evaluation."""

    def test_invalid_literal_can_be_caught_as_an_isaacsim_exception(self) -> None:
        """Preserve the specific error, legacy catch, and parsing cause."""
        with self.assertRaises(IsaacSimException) as error:
            parse_value_text("[", Sdf.ValueTypeNames.IntArray)
        self.assertIsInstance(error.exception, ValueEditError)
        self.assertIsInstance(error.exception, ValueError)
        self.assertIsInstance(error.exception.__cause__, SyntaxError)

    def test_supported_scalar_vector_and_array_values(self) -> None:
        """Keep typed USD values compatible with existing prototype inputs."""
        self.assertEqual(parse_value_text("3.5", Sdf.ValueTypeNames.Float), 3.5)
        self.assertEqual(parse_value_text("true", Sdf.ValueTypeNames.Bool), True)
        self.assertEqual(parse_value_text("bare token", Sdf.ValueTypeNames.Token), "bare token")
        self.assertEqual(parse_value_text("[1, 2, 3]", Sdf.ValueTypeNames.Float3), Gf.Vec3f(1, 2, 3))
        values = parse_value_text("[1, 2]", Sdf.ValueTypeNames.IntArray)
        self.assertIsInstance(values, Vt.IntArray)
        self.assertEqual(list(values), [1, 2])
        self.assertEqual(str(parse_value_text("textures/a.png", Sdf.ValueTypeNames.Asset).path), "textures/a.png")

    def test_numeric_bounds_and_standard_math_types(self) -> None:
        """Preserve integer vector types and reject out-of-range numeric values."""
        self.assertEqual(parse_value_text("[1, 2, 3]", Sdf.ValueTypeNames.Int3), Gf.Vec3i(1, 2, 3))
        self.assertEqual(parse_value_text("[-2147483648, 0, 0]", Sdf.ValueTypeNames.Int3), Gf.Vec3i(-(2**31), 0, 0))
        self.assertEqual(parse_value_text("[1, 0, 0, 0]", Sdf.ValueTypeNames.Quatf), Gf.Quatf(1, Gf.Vec3f(0)))
        self.assertEqual(parse_value_text("[[1, 0], [0, 1]]", Sdf.ValueTypeNames.Matrix2d), Gf.Matrix2d(1))
        for raw, type_name in (
            ("2147483648", Sdf.ValueTypeNames.Int),
            ("-1", Sdf.ValueTypeNames.UInt),
            ("18446744073709551616", Sdf.ValueTypeNames.UInt64),
            ("-9223372036854775809", Sdf.ValueTypeNames.Int64),
            ("1e400", Sdf.ValueTypeNames.Double),
            ("1e40", Sdf.ValueTypeNames.Float),
            ("[2147483648, 0, 0]", Sdf.ValueTypeNames.Int3),
            ("[1.0, 0, 0]", Sdf.ValueTypeNames.Int3),
            ("[2147483648]", Sdf.ValueTypeNames.IntArray),
        ):
            with self.subTest(raw=raw), self.assertRaises(ValueEditError):
                parse_value_text(raw, type_name)

    def test_editor_text_round_trips_supported_values(self) -> None:
        """Editable text is distinct from a Gf or Vt display representation."""
        for value, type_name in (
            ("hello", Sdf.ValueTypeNames.String),
            (Sdf.AssetPath("textures/a.png"), Sdf.ValueTypeNames.Asset),
            (Gf.Vec3f(1, 2, 3), Sdf.ValueTypeNames.Float3),
            (Gf.Vec3i(1, 2, 3), Sdf.ValueTypeNames.Int3),
            (Gf.Quatf(1, Gf.Vec3f(0)), Sdf.ValueTypeNames.Quatf),
            (Gf.Matrix2d(1), Sdf.ValueTypeNames.Matrix2d),
            (Vt.IntArray([1, 2]), Sdf.ValueTypeNames.IntArray),
        ):
            with self.subTest(type_name=str(type_name)):
                text = format_edit_value(value, type_name)
                self.assertEqual(parse_value_text(text, type_name), value)
        with self.assertRaises(ValueEditError):
            format_edit_value(None, Sdf.ValueTypeNames.Float)

    def test_path_lists_require_absolute_paths(self) -> None:
        """Accept explicit and simple path syntax without permitting relative targets."""
        self.assertEqual(tuple(map(str, parse_path_list_text("['/World/A', '/World/B']"))), ("/World/A", "/World/B"))
        self.assertEqual(tuple(map(str, parse_path_list_text("/World/A, /World/B"))), ("/World/A", "/World/B"))
        with self.assertRaisesRegex(ValueEditError, "absolute"):
            parse_path_list_text("['relative/path']")

    def test_malformed_or_excessive_input_is_rejected(self) -> None:
        """Reject executable input, unbounded lists, and lossy scalar coercion."""
        for raw, type_name in (
            ("__import__('os').system('true')", Sdf.ValueTypeNames.Float),
            ("3.2", Sdf.ValueTypeNames.Int),
            ("1", Sdf.ValueTypeNames.Bool),
            ("[1, 2]", Sdf.ValueTypeNames.Float),
            ("x" * 4097, Sdf.ValueTypeNames.String),
            ("[" + ",".join("1" for _ in range(129)) + "]", Sdf.ValueTypeNames.IntArray),
        ):
            with self.subTest(raw=raw[:40]), self.assertRaises(ValueEditError):
                parse_value_text(raw, type_name)
        with self.assertRaises(ValueEditError):
            parse_path_list_text("[" + ",".join(repr(f"/P{i}") for i in range(129)) + "]")


if __name__ == "__main__":
    unittest.main()
