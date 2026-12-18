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

"""Find expression variables in authored layer data, including unloaded conditional arcs."""

from __future__ import annotations

import re
from functools import lru_cache

from pxr import Sdf

# Find unescaped `${name}` references and preserve quoted tokens when identifying `defined("name")` calls.
_TOKENS: re.Pattern[str] = re.compile(r""""(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'|\w+|[^\s]""")
_REFERENCES: re.Pattern[str] = re.compile(r"\\.|\$\{(\w+)\}")


@lru_cache(maxsize=1024)
def _expression_variables(text: str) -> frozenset[str]:
    """Read variable references and literal names passed to defined().

    Args:
        text: Authored expression, including backticks.

    Returns:
        Variable names, or an empty set for invalid expressions.
    """
    if not Sdf.VariableExpression.IsExpression(text) or not Sdf.VariableExpression(text):
        return frozenset()
    names = {match[1] for match in _REFERENCES.finditer(text) if match[1]}
    # Tokenize quoted strings as a unit so text such as 'defined("ROS")' is not a function call.
    tokens = _TOKENS.findall(text[1:-1])
    for index, token in enumerate(tokens[:-1]):
        if token == "defined" and tokens[index + 1] == "(":
            for argument in tokens[index + 2 :]:
                if argument == ")":
                    break
                if argument.startswith(('"', "'")):
                    name = Sdf.VariableExpression(f"`{argument}`").Evaluate({}).value
                    if isinstance(name, str):
                        names.add(name)
    return frozenset(names)


def _asset_variables(value: object) -> set[str]:
    """Find expressions in asset-valued metadata and attribute values.

    Args:
        value: USD field value, possibly a dictionary or array.

    Returns:
        Variable names used by asset paths.
    """
    if isinstance(value, Sdf.AssetPath):
        return set(_expression_variables(value.path))
    if isinstance(value, dict):
        value = value.values()
    elif not isinstance(value, (list, tuple, Sdf.AssetPathArray)):
        return set()
    return {name for item in value for name in _asset_variables(item)}


def find_variables(layer: Sdf.Layer) -> set[str]:
    """Find variables without opening conditional assets.

    Args:
        layer: Loaded layer to inspect.

    Returns:
        Variable names used by authored expressions.
    """
    names = {name for path in layer.GetExternalReferences() for name in _expression_variables(path)}

    def visit(path: Sdf.Path) -> None:
        spec = layer.GetObjectAtPath(path)
        if spec is None:
            return
        for key in spec.ListInfoKeys():
            # Layer offsets have no Python field converter, and numeric samples can be very large.
            if key == "subLayerOffsets" or (
                key in ("default", "timeSamples")
                and isinstance(spec, Sdf.AttributeSpec)
                and spec.typeName not in (Sdf.ValueTypeNames.Asset, Sdf.ValueTypeNames.AssetArray)
            ):
                continue
            value = spec.GetInfo(key)
            names.update(_asset_variables(value))
            if key in ("variantSelection", "expressionVariables"):
                for text in value.values():
                    if isinstance(text, str):
                        names.update(_expression_variables(text))

    layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    return names
