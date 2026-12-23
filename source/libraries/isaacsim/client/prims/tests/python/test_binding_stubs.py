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

"""Verify that generated prim binding stubs expose public Python type names."""

from __future__ import annotations

import ast
import re
from pathlib import Path

from isaacsim.client.prims.bindings import _bindings


def test_generated_context_annotations_use_public_python_type() -> None:
    """Context arguments must name the public interface type instead of the native C++ type."""
    stub_path = Path(_bindings.__file__).with_name("_bindings.pyi")
    stub_text = stub_path.read_text(encoding="utf-8")
    ast.parse(stub_text, filename=str(stub_path))

    assert "context: isaacsim.common.interfaces" in stub_text
    assert re.search(r"isaacsim\.common\.interfaces\.(?:bindings\._bindings\.)?IContext\b", stub_text)
    assert "isaacsim::" not in stub_text
    assert "std::" not in stub_text


def test_generated_value_annotations_are_typed() -> None:
    """Attribute and metadata values, and the abstract ``define`` methods, must have precise stub annotations."""
    stub_path = Path(_bindings.__file__).with_name("_bindings.pyi")
    stub_text = stub_path.read_text(encoding="utf-8")

    # no parameter or return annotated as a bare 'object'
    assert not re.search(r"(:|->) object\b", stub_text), "a binding is annotated with 'object'"
    for method in ["get_attribute_values", "get_property_metadata"]:
        match = re.search(rf"def {method}\(.*\) -> (.+):", stub_text)
        assert match is not None, method
        assert "warp.array" in match.group(1) and "list[str]" in match.group(1), method
    for method in ["set_attribute_values", "set_property_metadata"]:
        match = re.search(rf"def {method}\(.*values: (.+), \*, indices", stub_text)
        assert match is not None, method
        assert "warp.array" in match.group(1) and "str" in match.group(1), method
    # the abstract base classes declare that 'define' never returns
    for class_name in ["Light", "Shape", "PointBased"]:
        match = re.search(rf"class {class_name}\(.*?def define\(\*args, \*\*kwargs\) -> (\S+):", stub_text, re.DOTALL)
        assert match is not None, class_name
        assert match.group(1).endswith("NoReturn"), (class_name, match.group(1))
