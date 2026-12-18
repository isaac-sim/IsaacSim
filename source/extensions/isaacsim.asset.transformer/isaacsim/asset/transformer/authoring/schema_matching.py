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

"""Portable API-schema property ownership shared with batch routing rules."""

from __future__ import annotations

from pxr import Usd

__all__ = ["get_schema_property_namespace", "props_from_applied_api_token", "schema_owns_property"]


def props_from_applied_api_token(schema_token: object) -> set[str]:
    """Return registry property names for an applied API, when available.

    Args:
        schema_token: Applied API schema token.

    Returns:
        Registry property names, or an empty set when unavailable.
    """
    schema, separator, instance = str(schema_token).partition(":")
    definition = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(schema)
    if definition is None:
        return set()
    return {
        str(name).replace("__INSTANCE_NAME__", instance) if separator else str(name)
        for name in definition.GetPropertyNames()
    }


def get_schema_property_namespace(schema_token: object) -> str | None:
    """Derive the namespace batch routing uses for an applied API token.

    Args:
        schema_token: Applied API schema token.

    Returns:
        Property namespace prefix or ``None``.
    """
    token = str(schema_token)
    definition = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(schema_token)
    props = definition.GetPropertyNames() if definition else ()
    if props:
        first = str(props[0])
        if ":" in first:
            return first.rsplit(":", 1)[0] + ":"
    if ":" in token:
        schema, instance = token.split(":", 1)
        if not schema.endswith("API"):
            return None
        base = schema[:-3]
        if base.startswith("Physics"):
            namespace = base[7:].lower()
        elif base.startswith("Physx"):
            namespace = "physx" + base[5:]
        else:
            namespace = base[0].lower() + base[1:] if base else ""
        return f"{namespace}:{instance}:" if namespace else None
    if token.endswith("API"):
        base = token[:-3]
        if base.startswith("Physx"):
            return base[0].lower() + base[1:] + ":"
        if base.startswith("Physics"):
            return "physics:"
    return None


def schema_owns_property(schema_token: object, property_name: str) -> bool:
    """Match registry names or the fallback namespace used by batch rules.

    Args:
        schema_token: Applied API schema token.
        property_name: Exact property name to classify.

    Returns:
        Whether batch schema routing would include the property.
    """
    names = props_from_applied_api_token(schema_token)
    if names:
        return property_name in names
    namespace = get_schema_property_namespace(schema_token)
    return namespace is not None and property_name.startswith(namespace)
