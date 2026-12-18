# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Compact property names for Kit views that flatten native Property panel groups."""

from __future__ import annotations

import re
from collections import Counter
from collections.abc import Iterable

__all__ = ["property_label", "property_labels"]

_LOWERCASE_WORDS = frozenset({"as", "of", "a", "in", "from"})


def _humanize(token: str) -> str:
    """Split a USD token into native-style display words.

    Args:
        token: One namespace or property-name token.

    Returns:
        Readable words preserving native lowercase connector words.
    """
    spaced = re.sub(r"(?<=[A-Z])(?=[A-Z][a-z])", " ", token.replace("_", " "))
    spaced = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", " ", spaced)
    return " ".join(word.lower() if word.lower() in _LOWERCASE_WORDS else word.capitalize() for word in spaced.split())


def _schema_spec(prim: object, property_name: str) -> object | None:
    """Find the composed schema property definition without traversing the stage.

    Args:
        prim: Composed USD prim.
        property_name: Full raw property name.

    Returns:
        Schema property spec, when defined.
    """
    definition = prim.GetPrimDefinition()
    return definition.GetSchemaPropertySpec(property_name) if definition else None


def property_label(prim: object, property_name: str, *, collision: bool = False) -> str:
    """Resolve a property label using authored, schema, then native-style names.

    Args:
        prim: Composed USD prim.
        property_name: Full raw property name.
        collision: Whether another property on this prim has the same short label.

    Returns:
        Readable label, with context for multiple-apply or colliding names.
    """
    prop = prim.GetProperty(property_name) if prim else None
    if not prop:
        return property_name
    display_name = prop.GetDisplayName()
    if prop.HasAuthoredMetadata("displayName") and display_name:
        return display_name
    spec = _schema_spec(prim, property_name)
    schema_display_name = spec.displayName if spec else ""
    short_name = display_name if display_name and display_name != property_name else schema_display_name
    if not short_name:
        short_name = _humanize(property_name.rsplit(":", 1)[-1])
    parts = property_name.split(":")
    instance = ""
    if spec and "__INSTANCE_NAME__" in spec.name:
        index = spec.name.split(":").index("__INSTANCE_NAME__")
        if index < len(parts) - 1:
            instance = parts[index]
    if instance:
        return f"{short_name} ({_humanize(instance)})"
    if collision and len(parts) > 1:
        context = " ".join(_humanize(part) for part in parts[:-1])
        return f"{short_name} ({context})"
    return short_name


def property_labels(prim: object, names: Iterable[str]) -> dict[str, str]:
    """Resolve a prim's labels once, disambiguating repeated short names.

    Args:
        prim: Composed USD prim.
        names: Property names shown in this view.

    Returns:
        Raw property names mapped to compact labels.
    """
    names = tuple(names)
    short_counts = Counter(_humanize(name.rsplit(":", 1)[-1]) for name in names)
    return {
        name: property_label(prim, name, collision=short_counts[_humanize(name.rsplit(":", 1)[-1])] > 1)
        for name in names
    }
