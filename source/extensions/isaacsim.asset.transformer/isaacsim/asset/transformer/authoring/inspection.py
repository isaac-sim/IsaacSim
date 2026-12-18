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

"""Read-only USD composition and property queries for asset authoring.

Adapted from the USD query behavior in NVIDIA's ``isaacsim.util.layer_stack``
prototype, commit 85894da8e1fca0cef92bd575b54b73455cf7fe2c (Apache-2.0).
The records contain no live USD objects so a caller can retain a snapshot safely.
"""

from __future__ import annotations

from dataclasses import dataclass

from pxr import Sdf, Usd

__all__ = [
    "CompositionSite",
    "PrimInspection",
    "PropertyInspection",
    "PropertyOpinion",
    "inspect_prim",
    "inspect_property",
    "map_occurrence_to_layer",
]


@dataclass(frozen=True, slots=True)
class CompositionSite:
    """One authored layer site contributing to an occurrence.

    ``spec_path`` is in the layer's namespace; ``composed_path`` is in the
    supplied stage's namespace. ``arc_type`` identifies the Pcp node that
    provides the mapping. A source layer may have several sites.
    """

    layer_identifier: str
    spec_path: str
    composed_path: str
    arc_type: str


@dataclass(frozen=True, slots=True)
class PrimInspection:
    """A selected prim and its composition sites in strong-to-weak traversal order."""

    path: str
    type_name: str
    properties: tuple[str, ...]
    sites: tuple[CompositionSite, ...]


@dataclass(frozen=True, slots=True)
class PropertyOpinion:
    """An authored property spec, without a mutable USD spec reference.

    ``supplies_value`` identifies the resolved default/sample/block site;
    ``masked`` identifies other value opinions in the requested time domain.
    Clip sources and relationship list composition do not claim a single site.
    ``strongest`` marks the first property spec in the USD stack. It does not
    imply that this spec supplies the resolved value: a stronger spec may
    contain only metadata, connections, or a blocked value.
    """

    layer_identifier: str
    spec_path: str
    kind: str
    value_source: str
    value_text: str
    strongest: bool
    supplies_value: bool = False
    masked: bool = False


@dataclass(frozen=True, slots=True)
class PropertyInspection:
    """A composed property value and its authored opinions."""

    path: str
    kind: str
    value_source: str
    value_text: str
    connections_or_targets: tuple[str, ...]
    opinions: tuple[PropertyOpinion, ...]
    value_layer_identifier: str = ""
    value_spec_path: str = ""


def _valid_prim(stage: Usd.Stage, path: str) -> Usd.Prim:
    if stage is None:
        raise ValueError("A stage is required")
    sdf_path = Sdf.Path(path)
    if not sdf_path.IsAbsolutePath() or not sdf_path.IsPrimPath():
        raise ValueError(f"Expected an absolute prim path: {path}")
    prim = stage.GetPrimAtPath(sdf_path)
    if not prim or not prim.IsValid():
        raise ValueError(f"Prim does not exist: {path}")
    return prim


def _walk_nodes(node: object) -> list[object]:
    nodes = [node]
    for child in node.children:
        nodes.extend(_walk_nodes(child))
    return nodes


def _walk_layer_tree(tree: object) -> list[Sdf.Layer]:
    layers = [tree.layer]
    for child in tree.childTrees:
        layers.extend(_walk_layer_tree(child))
    return layers


def _composition_sites(prim: Usd.Prim, layer_identifier: str | None = None) -> tuple[CompositionSite, ...]:
    index = prim.GetPrimIndex()
    if index is None or not index.IsValid():
        return ()
    composed_path = prim.GetPath()
    sites: list[CompositionSite] = []
    seen: set[tuple[str, str, str]] = set()
    for node in _walk_nodes(index.rootNode):
        tree = node.layerStack.layerTree
        if tree is None:
            continue
        for layer in _walk_layer_tree(tree):
            if layer is None or (layer_identifier is not None and layer.identifier != layer_identifier):
                continue
            spec_path = Usd.EditTarget(layer, node).MapToSpecPath(composed_path)
            if spec_path.isEmpty or layer.GetPrimAtPath(spec_path) is None:
                continue
            key = (layer.identifier, str(spec_path), str(node.arcType))
            if key in seen:
                continue
            seen.add(key)
            sites.append(
                CompositionSite(
                    layer_identifier=layer.identifier,
                    spec_path=str(spec_path),
                    composed_path=str(composed_path),
                    arc_type=str(node.arcType),
                )
            )
    return tuple(sites)


def inspect_prim(stage: Usd.Stage, prim_path: str) -> PrimInspection:
    """Inspect a composed prim using only the supplied stage and path.

    Args:
        stage: Stage containing the occurrence.
        prim_path: Absolute composed prim path.

    Returns:
        Immutable prim snapshot.
    """
    prim = _valid_prim(stage, prim_path)
    return PrimInspection(
        path=str(prim.GetPath()),
        type_name=prim.GetTypeName() or "",
        properties=tuple(sorted(prop.GetName() for prop in prim.GetProperties())),
        sites=_composition_sites(prim),
    )


def map_occurrence_to_layer(stage: Usd.Stage, prim_path: str, layer_identifier: str) -> tuple[CompositionSite, ...]:
    """Map an occurrence to existing specs in one layer.

    Empty results mean the layer has no authored prim site for this occurrence.
    Multiple results are retained because a layer may compose through several arcs.

    Args:
        stage: Stage containing the occurrence.
        prim_path: Absolute composed prim path.
        layer_identifier: Exact identifier of the target layer.

    Returns:
        Every distinct authored site in that layer.

    Raises:
        ValueError: If ``layer_identifier`` is empty.
    """
    if not layer_identifier:
        raise ValueError("A layer identifier is required")
    return _composition_sites(_valid_prim(stage, prim_path), layer_identifier)


def _attribute_source(attr: Usd.Attribute, time_code: Usd.TimeCode) -> str:
    source = attr.GetResolveInfo(time_code).GetSource()
    if source == Usd.ResolveInfoSourceNone:
        return "no_value"
    if source == Usd.ResolveInfoSourceFallback:
        return "fallback"
    if source == Usd.ResolveInfoSourceTimeSamples:
        return "time_samples"
    if source == Usd.ResolveInfoSourceValueClips:
        return "value_clips"
    spline = getattr(Usd, "ResolveInfoSourceSpline", None)
    if spline is not None and source == spline:
        return "spline"
    if attr.IsCustom():
        return "custom"
    return "default"


def _opinion_source(spec: Sdf.AttributeSpec, is_custom: bool) -> str:
    if isinstance(spec.default, Sdf.ValueBlock):
        return "blocked"
    if spec.GetNumTimeSamples() > 0:
        return "time_samples"
    if spec.HasDefaultValue() or spec.HasInfo("default"):
        return "custom" if is_custom else "default"
    return "no_value"


_DISPLAY_ITEMS = 8
_DISPLAY_SAMPLE = 3
_DISPLAY_CHARS = 240


def _display_value(value: object, depth: int = 0) -> str:
    """Format a bounded UI label without serializing large USD arrays.

    Args:
        value: Resolved or authored property value.
        depth: Nested collection depth used to bound recursive samples.

    Returns:
        Exact repr for small values, or a type/count/sample summary.
    """
    if isinstance(value, str) and len(value) > _DISPLAY_CHARS:
        return f"{repr(value[:80])}... ({len(value)} characters)"
    vt_array = type(value).__module__ == "pxr.Vt" and type(value).__name__.endswith("Array")
    if vt_array or isinstance(value, (list, tuple)):
        count = len(value)
        if depth >= 2:
            return f"{type(value).__name__}({count} items)"
        sample_count = min(count, _DISPLAY_ITEMS if count <= _DISPLAY_ITEMS else _DISPLAY_SAMPLE)
        items = [_display_value(value[index], depth + 1) for index in range(sample_count)]
        sampled_length = sum(map(len, items))
        if count <= _DISPLAY_ITEMS and sampled_length <= _DISPLAY_CHARS:
            if vt_array and all(
                not isinstance(value[index], (list, tuple))
                and not (
                    isinstance(value[index], str)
                    and len(value[index]) > 80
                    or type(value[index]).__module__ == "pxr.Vt"
                )
                for index in range(count)
            ):
                return repr(value)
            if isinstance(value, list):
                return "[" + ", ".join(items) + "]"
            if isinstance(value, tuple):
                return "(" + ", ".join(items) + ("," if count == 1 else "") + ")"
        sample = ", ".join(item[:64] + "..." if len(item) > 64 else item for item in items)
        return f"{type(value).__name__}({count} items: {sample}, ...)"
    return repr(value)


def _display_paths(paths: object) -> str:
    """Show a bounded sample of authored path-list items.

    Args:
        paths: USD list-operation items.

    Returns:
        Existing short-list syntax or count/sample summary.
    """
    count = len(paths)
    if count <= _DISPLAY_ITEMS:
        samples = [str(path) for path in paths]
        text = ", ".join(samples)
        if len(text) <= _DISPLAY_CHARS:
            return "{" + text + "}"
    samples = [str(paths[index]) for index in range(min(2, count))]
    sample = ", ".join(repr(path[:60]) + ("..." if len(path) > 60 else "") for path in samples)
    return f"{{{sample}, ...}} ({count} paths)"


def _opinion_value(spec: Sdf.AttributeSpec) -> str:
    samples = spec.GetNumTimeSamples()
    has_default = spec.HasDefaultValue() or spec.HasInfo("default")
    if samples:
        suffix = f", default={_display_value(spec.default)}" if has_default else ""
        return f"{samples} timeSamples{suffix}"
    if has_default:
        return _display_value(spec.default)
    connections = spec.connectionPathList.GetAddedOrExplicitItems()
    if connections:
        return f"connections={_display_paths(connections)}"
    return "<no value>"


def _resolved_value_site(attr: Usd.Attribute, time_code: Usd.TimeCode) -> tuple[str, str]:
    """Locate the authored value in USD's resolved composition node.

    Args:
        attr: Composed attribute to inspect.
        time_code: Requested resolution time.

    Returns:
        Layer identifier and spec path, or empty strings for fallback, clips,
        or an absent value. Clips may resolve from files outside the spec stack.
    """
    info = attr.GetResolveInfo(time_code)
    source = info.GetSource()
    if source in (Usd.ResolveInfoSourceFallback, Usd.ResolveInfoSourceValueClips):
        return "", ""
    node = info.GetNode()
    if not node:
        # A blocking opinion can have no value-producing resolve node.
        if info.ValueIsBlocked():
            for spec in attr.GetPropertyStack(time_code):
                if spec.HasInfo("default") and isinstance(spec.default, Sdf.ValueBlock):
                    return spec.layer.identifier, str(spec.path)
        return "", ""
    for layer in node.layerStack.layers:
        path = Usd.EditTarget(layer, node).MapToSpecPath(attr.GetPath())
        spec = layer.GetAttributeAtPath(path)
        if spec is None:
            continue
        if source == Usd.ResolveInfoSourceTimeSamples:
            supplies = spec.GetNumTimeSamples() > 0
        elif source == getattr(Usd, "ResolveInfoSourceSpline", None):
            supplies = spec.HasInfo("spline")
        else:
            supplies = spec.HasInfo("default")
        if supplies:
            return layer.identifier, str(spec.path)
    return "", ""


def inspect_property(
    stage: Usd.Stage,
    prim_path: str,
    property_name: str,
    time_code: Usd.TimeCode | None = None,
) -> PropertyInspection:
    """Inspect one composed property and its authored layer opinions.

    Args:
        stage: Stage containing the occurrence.
        prim_path: Absolute composed prim path.
        property_name: Exact property name.
        time_code: Time to resolve, defaulting to USD default time.

    Returns:
        Immutable composed value and authored opinion snapshot.

    Raises:
        ValueError: If the prim or property does not exist.
    """
    prim = _valid_prim(stage, prim_path)
    prop = prim.GetProperty(property_name)
    if not prop or not prop.IsValid():
        raise ValueError(f"Property does not exist: {prim_path}.{property_name}")
    time_code = time_code if time_code is not None else Usd.TimeCode.Default()
    value_site = ("", "")
    if isinstance(prop, Usd.Attribute):
        value_site = _resolved_value_site(prop, time_code)
        kind = "attribute"
        source = _attribute_source(prop, time_code)
        value = prop.Get(time_code)
        value_text = _display_value(value) if source != "no_value" else "<no value>"
        paths = tuple(str(path) for path in prop.GetConnections())
    elif isinstance(prop, Usd.Relationship):
        kind = "relationship"
        paths = tuple(str(path) for path in prop.GetTargets())
        value_text = _display_value(list(paths))
        source = "custom"
    else:
        raise ValueError(f"Unsupported property kind: {prim_path}.{property_name}")
    opinions: list[PropertyOpinion] = []
    for index, stack_spec in enumerate(prop.GetPropertyStack(time_code)):
        layer = stack_spec.layer
        # Re-resolve via the layer API: isinstance on stack results varies by USD binding.
        spec = (
            layer.GetAttributeAtPath(stack_spec.path)
            if kind == "attribute"
            else layer.GetRelationshipAtPath(stack_spec.path)
        )
        if spec is None:
            continue
        if kind == "attribute":
            opinion_source = _opinion_source(spec, prop.IsCustom())
            opinion_value = _opinion_value(spec)
        else:
            opinion_source = "custom"
            opinion_value = _display_value([str(path) for path in spec.targetPathList.GetAddedOrExplicitItems()])
        opinions.append(
            PropertyOpinion(
                layer_identifier=layer.identifier,
                spec_path=str(spec.path),
                kind=kind,
                value_source=opinion_source,
                value_text=opinion_value,
                strongest=index == 0,
                supplies_value=(layer.identifier, str(spec.path)) == value_site,
                masked=(
                    kind == "attribute"
                    and bool(value_site[0])
                    and (layer.identifier, str(spec.path)) != value_site
                    and opinion_source != "no_value"
                    and (not time_code.IsDefault() or spec.HasInfo("default"))
                ),
            )
        )
    return PropertyInspection(
        path=str(prop.GetPath()),
        kind=kind,
        value_source=source,
        value_text=value_text,
        connections_or_targets=paths,
        opinions=tuple(opinions),
        value_layer_identifier=value_site[0],
        value_spec_path=value_site[1],
    )
