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

"""Pure, conservative property matching against ordered transformer profiles."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import PurePosixPath

from isaacsim.asset.transformer.authoring.pattern_matching import (
    compile_patterns,
    matches_any_pattern,
    matches_prim_filter,
)
from isaacsim.asset.transformer.authoring.schema_matching import schema_owns_property
from isaacsim.asset.transformer.models import RuleProfile, RuleSpec
from pxr import Sdf, Usd

__all__ = ["RouteDecision", "route_property", "route_schema", "route_prim"]


@dataclass(frozen=True, slots=True)
class RouteDecision:
    """A proposed rule destination or an explicit unresolved reason."""

    status: str
    destination: str
    rule_name: str
    rule_type: str
    schema_token: str
    reason: str


def _rule_destination(rule: RuleSpec) -> str:
    suffix = rule.type.rsplit(".", 1)[-1]
    default = {"SchemaRoutingRule": "schemas.usda", "PrimRoutingRule": "prims.usda"}.get(suffix, "properties.usda")
    stage_name = rule.params.get("stage_name") or default
    if not isinstance(stage_name, str) or not stage_name:
        return ""
    path = PurePosixPath(rule.destination or "") / stage_name
    if path.is_absolute() or ".." in path.parts:
        return ""
    return str(path)


def _prim_matches(rule: RuleSpec, prim: Usd.Prim, source_prim_path: str | None = None) -> bool:
    params = rule.params
    scope = params.get("scope") or "/"
    path = source_prim_path or str(prim.GetPath())
    if not path.startswith(scope.rstrip("/") + "/") and path != scope:
        return False
    return matches_prim_filter(
        path.rsplit("/", 1)[-1], params.get("prim_names") or [".*"], params.get("ignore_prim_names")
    )


def _whole_prim_matches(rule: RuleSpec, prim: Usd.Prim, source_prim_path: str | None) -> bool:
    """Include descendants carried by a matching whole-prim batch rule.

    Args:
        rule: Whole-prim rule to match.
        prim: Composed prim owning the edited opinion.
        source_prim_path: Optional asset-namespace path for scope matching.

    Returns:
        Whether this prim or an ancestor matches the rule.
    """
    path = source_prim_path or str(prim.GetPath())
    types = compile_patterns(rule.params.get("prim_types"))
    ignored = compile_patterns(rule.params.get("ignore_prim_types"))
    while prim and path != "/":
        if (
            _prim_matches(rule, prim, path)
            and matches_any_pattern(prim.GetTypeName(), types)
            and not matches_any_pattern(prim.GetTypeName(), ignored)
        ):
            return True
        prim = prim.GetParent()
        path = str(Sdf.Path(path).GetParentPath())
    return False


def route_property(
    profile: RuleProfile, prim: Usd.Prim, property_name: str, *, source_prim_path: str | None = None
) -> RouteDecision:
    """Match one property using enabled rule order, filters, and schema ownership.

    The first definitive property, schema, or whole-prim match wins.
    Whole-prim rules own every authored property on a matching prim.

    Args:
        profile: Batch transformer profile whose rule predicates are shared.
        prim: Composed USD prim that owns the property.
        property_name: Exact USD property name.
        source_prim_path: Optional path in the authored asset namespace for rule scope filters.

    Returns:
        Proposed destination and originating rule, or an unresolved reason.
    """
    if not prim or not prim.IsValid() or not prim.GetProperty(property_name):
        return RouteDecision("unmatched", "", "", "", "", "Property is absent")
    for rule in profile.rules:
        if not rule.enabled:
            continue
        suffix = rule.type.rsplit(".", 1)[-1]
        if suffix == "PrimRoutingRule":
            if _whole_prim_matches(rule, prim, source_prim_path):
                destination = _rule_destination(rule)
                return RouteDecision(
                    "routed" if destination else "unsupported",
                    destination,
                    rule.name,
                    rule.type,
                    "",
                    "Matched whole-prim rule" if destination else "Rule has no safe destination",
                )
            continue
        if not _prim_matches(rule, prim, source_prim_path):
            continue
        if suffix == "PropertyRoutingRule":
            patterns = compile_patterns(rule.params.get("properties"))
            ignored = compile_patterns(rule.params.get("ignore_properties"))
            if not patterns or not matches_any_pattern(property_name, patterns):
                continue
            if matches_any_pattern(property_name, ignored):
                continue
            destination = _rule_destination(rule)
            if not destination:
                return RouteDecision("unsupported", "", rule.name, rule.type, "", "Rule has no safe destination")
            return RouteDecision("routed", destination, rule.name, rule.type, "", "Matched property pattern")
        if suffix == "SchemaRoutingRule":
            patterns = compile_patterns(rule.params.get("schemas"))
            ignored = compile_patterns(rule.params.get("ignore_schemas"))
            for token in (str(schema) for schema in prim.GetAppliedSchemas()):
                if not matches_any_pattern(token, patterns) or matches_any_pattern(token, ignored):
                    continue
                if schema_owns_property(token, property_name):
                    destination = _rule_destination(rule)
                    if not destination:
                        return RouteDecision(
                            "unsupported", "", rule.name, rule.type, token, "Rule has no safe destination"
                        )
                    return RouteDecision(
                        "routed", destination, rule.name, rule.type, token, "Matched applied API property"
                    )
    return RouteDecision("unmatched", "", "", "", "", "No enabled rule owns this property")


def route_schema(
    profile: RuleProfile, prim: Usd.Prim, token: str, *, source_prim_path: str | None = None
) -> RouteDecision:
    """Route an added applied API token using the same ordered schema rules.

    Args:
        profile: Ordered transformer profile.
        prim: Composed prim with the applied API.
        token: Applied API token, including its instance name when applicable.
        source_prim_path: Optional asset-namespace path for scope matching.

    Returns:
        Owning schema or whole-prim route, or an unresolved reason.
    """
    for rule in profile.rules:
        if not rule.enabled:
            continue
        if rule.type.rsplit(".", 1)[-1] == "PrimRoutingRule" and _whole_prim_matches(rule, prim, source_prim_path):
            destination = _rule_destination(rule)
            return RouteDecision(
                "routed" if destination else "unsupported",
                destination,
                rule.name,
                rule.type,
                token,
                "Matched whole-prim rule" if destination else "Rule has no safe destination",
            )
        if not _prim_matches(rule, prim, source_prim_path):
            continue
        if rule.type.rsplit(".", 1)[-1] != "SchemaRoutingRule":
            continue
        if not matches_any_pattern(token, compile_patterns(rule.params.get("schemas"))):
            continue
        if matches_any_pattern(token, compile_patterns(rule.params.get("ignore_schemas"))):
            continue
        destination = _rule_destination(rule)
        return RouteDecision(
            "routed" if destination else "unsupported",
            destination,
            rule.name,
            rule.type,
            token,
            "Matched applied API" if destination else "Rule has no safe destination",
        )
    return RouteDecision("unmatched", "", "", "", token, "No enabled rule owns this applied API")


def route_prim(profile: RuleProfile, prim: Usd.Prim, *, source_prim_path: str | None = None) -> RouteDecision:
    """Route a prim definition or metadata through its whole-prim owner.

    Args:
        profile: Ordered transformer profile.
        prim: Composed prim whose definition or metadata changed.
        source_prim_path: Optional asset-namespace path for scope matching.

    Returns:
        Owning whole-prim route, or an unresolved reason.
    """
    for rule in profile.rules:
        if rule.enabled and rule.type.rsplit(".", 1)[-1] == "PrimRoutingRule":
            if _whole_prim_matches(rule, prim, source_prim_path):
                destination = _rule_destination(rule)
                return RouteDecision(
                    "routed" if destination else "unsupported",
                    destination,
                    rule.name,
                    rule.type,
                    "",
                    "Matched whole-prim rule" if destination else "Rule has no safe destination",
                )
    return RouteDecision("unmatched", "", "", "", "", "No enabled rule owns this prim")
