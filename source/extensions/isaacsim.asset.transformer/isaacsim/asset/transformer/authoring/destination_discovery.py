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

"""Read-only destination inventory from active mappings and authored declarations."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from isaacsim.asset.transformer.authoring.edit_transaction import _target_nodes
from isaacsim.asset.transformer.authoring.inspection import _valid_prim, _walk_layer_tree, _walk_nodes
from isaacsim.asset.transformer.authoring.structure import (
    AssetStructureDetector,
    Eligibility,
    _arc_items,
    _resolve,
    _source_candidates,
)
from pxr import Pcp, Sdf, Usd

__all__ = ["DestinationSite", "discover_destination_sites"]


@dataclass(frozen=True, slots=True)
class DestinationSite:
    """One layer's occurrence mapping, property slot and write readiness.

    ``spec_prim_path`` is empty when USD has no unique active mapping. Empty
    property and prim specs at an active mapping are still authorable slots.
    ``impact_paths`` names other composed occurrences sharing this exact site.
    """

    layer_identifier: str
    role: str
    composed_prim_path: str
    spec_prim_path: str
    state: str
    editable: bool
    reason: str
    spec_property_path: str = ""
    arc_type: str = ""
    variant_set: str = ""
    variant_name: str = ""
    has_prim_spec: bool = False
    has_property_spec: bool = False
    impact_paths: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class _Declaration:
    identifier: str
    role: str
    variant_set: str
    variant_name: str
    missing: bool


def _resolve_declared_layer(
    anchor: Sdf.Layer, asset_path: str, *, open_missing: bool = True
) -> tuple[str, Sdf.Layer | None]:
    """Resolve a declared asset without touching stage load or variant state.

    Args:
        anchor: Layer containing the authored asset path.
        asset_path: Authored path to resolve.
        open_missing: Open declared layers absent from the layer registry.

    Returns:
        Stable identifier and resolved layer, if present.
    """
    if not asset_path:
        return "", None
    try:
        layer = _resolve(anchor, asset_path, open_missing=open_missing)
    except Exception:
        layer = None
    if layer is not None:
        return layer.identifier, layer
    if asset_path.startswith("anon:") or "://" in asset_path or Path(asset_path).is_absolute():
        return asset_path, None
    if anchor.realPath:
        return str((Path(anchor.realPath).parent / asset_path).resolve()), None
    return asset_path, None


def _source_layer(stage: Usd.Stage, prim: Usd.Prim, nominated: str | None) -> Sdf.Layer | None:
    if nominated is not None:
        layer = Sdf.Layer.Find(nominated)
        return layer if layer is not None and layer.GetPrimAtPath(f"/{layer.defaultPrim}") else None
    structure = AssetStructureDetector().inspect(stage, str(prim.GetPath()))
    if structure.status == Eligibility.ELIGIBLE:
        return Sdf.Layer.Find(structure.source_layer_identifier)
    candidates: list[Sdf.Layer] = []
    for layer, _ in _source_candidates(prim):
        source = layer.GetPrimAtPath(f"/{layer.defaultPrim}")
        if source is not None and (source.variantSets or _arc_items(source.referenceList)):
            candidates.append(layer)
    return candidates[0] if len(candidates) == 1 else None


def _declarations(source: Sdf.Layer, *, open_missing: bool = True) -> tuple[_Declaration, ...]:
    """Walk every authored arc below the source default prim without composing it.

    Args:
        source: Asset interface layer.
        open_missing: Open unloaded layers when following authored arcs.

    Returns:
        Deduplicated layer declarations, including inactive variant arcs.
    """
    source_prim = source.GetPrimAtPath(f"/{source.defaultPrim}")
    if source_prim is None:
        return ()
    found: dict[tuple[str, str, str], _Declaration] = {}
    visited: set[tuple[str, str]] = set()

    def walk_spec(anchor: Sdf.Layer, spec: Sdf.PrimSpec, variant_set: str = "", variant_name: str = "") -> None:
        for arc in _arc_items(spec.referenceList) + _arc_items(spec.payloadList):
            target_path = str(arc.primPath) if arc.primPath and not arc.primPath.isEmpty else ""
            if arc.assetPath:
                add(
                    anchor,
                    arc.assetPath,
                    "engine" if variant_set else "unknown",
                    variant_set,
                    variant_name,
                    target_path,
                )
            elif target_path:
                key = (anchor.identifier, target_path)
                if key not in visited:
                    visited.add(key)
                    target_spec = anchor.GetPrimAtPath(target_path)
                    if target_spec is not None:
                        walk_spec(anchor, target_spec, variant_set, variant_name)
        for child in spec.nameChildren.values():
            walk_spec(anchor, child, variant_set, variant_name)
        for set_name, variants in spec.variantSets.items():
            for name, variant in variants.variants.items():
                walk_spec(anchor, variant.primSpec, str(set_name), str(name))

    def add(
        anchor: Sdf.Layer,
        asset_path: str,
        role: str,
        variant_set: str = "",
        variant_name: str = "",
        target_path: str = "",
    ) -> None:
        identifier, layer = _resolve_declared_layer(anchor, asset_path, open_missing=open_missing)
        if not identifier:
            return
        found[(identifier, variant_set, variant_name)] = _Declaration(
            identifier, role, variant_set, variant_name, layer is None
        )
        if layer is None:
            return
        effective_path = target_path or (f"/{layer.defaultPrim}" if layer.defaultPrim else "")
        key = (identifier, effective_path)
        if key in visited:
            return
        visited.add(key)
        for subpath in layer.subLayerPaths:
            add(layer, subpath, "shared" if role == "engine" else "unknown", variant_set, variant_name, effective_path)
        target_spec = layer.GetPrimAtPath(effective_path) if effective_path else None
        if target_spec is not None:
            walk_spec(layer, target_spec, variant_set, variant_name)

    visited.add((source.identifier, str(source_prim.path)))
    for subpath in source.subLayerPaths:
        add(source, subpath, "unknown", target_path=str(source_prim.path))
    walk_spec(source, source_prim)
    return tuple(found.values())


def _preferred_active_match(matches: list[tuple[object, Sdf.Path]]) -> tuple[object, Sdf.Path] | None:
    """Select an exact nonvariant site when a layer also owns variant specs.

    Args:
        matches: Active composition nodes and their mapped prim paths.

    Returns:
        Unique site, or None when different active sites remain ambiguous.
    """
    if len(matches) == 1:
        return matches[0]
    unvarianted = [(node, path) for node, path in matches if not path.ContainsPrimVariantSelection()]
    return unvarianted[0] if len(unvarianted) == 1 else None


def _declared_mapping(prim: Usd.Prim, destination: Sdf.Layer) -> Pcp.MapFunction | None:
    """Prove a unique namespace and time mapping through inactive authored arcs.

    Only profile-recommended saves use this mapping; inactive layers remain
    unavailable as general edit targets. Live variant selections never change.

    Args:
        prim: Composed source occurrence.
        destination: Profile-recommended layer to map.

    Returns:
        Unique namespace and time mapping, or None for ambiguous or absent arcs.
    """
    stage = prim.GetStage()
    structure = AssetStructureDetector().inspect(stage, str(prim.GetPath()))
    if structure.status != Eligibility.ELIGIBLE:
        return None
    source = Sdf.Layer.Find(structure.source_layer_identifier)
    mappings: list[Pcp.MapFunction] = []

    def walk(
        layer: Sdf.Layer,
        source_root: Sdf.Path,
        composed_root: Sdf.Path,
        offset: Sdf.LayerOffset,
        ancestors: set[tuple[str, Sdf.Path]],
    ) -> None:
        if (layer.identifier, source_root) in ancestors or layer.identifier in stage.GetMutedLayers():
            return
        if not prim.GetPath().HasPrefix(composed_root):
            return
        ancestors = ancestors | {(layer.identifier, source_root)}
        mapping = Pcp.MapFunction({source_root: composed_root}, offset)
        if layer.identifier == destination.identifier and mapping not in mappings:
            mappings.append(mapping)
        for index, path in enumerate(layer.subLayerPaths):
            _, child = _resolve_declared_layer(layer, path)
            if child is not None:
                walk(child, source_root, composed_root, offset * layer.subLayerOffsets[index], ancestors)

        def walk_spec(spec: Sdf.PrimSpec) -> None:
            site = spec.path.StripAllVariantSelections()
            if not site.HasPrefix(source_root):
                return
            composed_site = site.ReplacePrefix(source_root, composed_root)
            for arc in _arc_items(spec.referenceList) + _arc_items(spec.payloadList):
                _, child = _resolve_declared_layer(layer, arc.assetPath) if arc.assetPath else ("", layer)
                if child is None:
                    continue
                target = arc.primPath or (
                    Sdf.Path(f"/{child.defaultPrim}") if child.defaultPrim else Sdf.Path.emptyPath
                )
                if not target.isEmpty:
                    walk(child, target, composed_site, offset * arc.layerOffset, ancestors)
            for child in spec.nameChildren.values():
                walk_spec(child)
            for variants in spec.variantSets.values():
                for variant in variants.variants.values():
                    walk_spec(variant.primSpec)

        root = layer.GetPrimAtPath(source_root)
        if root is not None:
            walk_spec(root)

    active_source = _preferred_active_match(_target_nodes(prim, source)) if source is not None else None
    if active_source is not None:
        source_node, _ = active_source
        walk(
            source,
            Sdf.Path(structure.source_default_prim_path),
            Sdf.Path(structure.composed_root_path),
            Usd.EditTarget(source, source_node).GetMapFunction().timeOffset,
            set(),
        )
    return mappings[0] if len(mappings) == 1 else None


def _impact_paths(stage: Usd.Stage, layer: Sdf.Layer, spec_path: str) -> tuple[str, ...]:
    impacted: set[str] = set()
    for prim in stage.TraverseAll():
        if any(str(path) == spec_path for _, path in _target_nodes(prim, layer)):
            impacted.add(str(prim.GetPath()))
    return tuple(sorted(impacted))


def discover_destination_sites(
    stage: Usd.Stage,
    prim_path: str,
    property_name: str | None = None,
    *,
    source_layer_identifier: str | None = None,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
    include_impact_paths: bool = True,
    _declarations_cache: dict[str, tuple[_Declaration, ...]] | None = None,
) -> tuple[DestinationSite, ...]:
    """List mapped slots and declared inactive, unloaded, muted or missing layers.

    Active rows may have no authored prim or property spec. Inactive rows never
    invent a spec path or claim writability. This query does not load payloads,
    change variant selections, unmute layers or relax layer permissions.

    Args:
        stage: Stage containing the selected occurrence.
        prim_path: Composed prim path to inspect.
        property_name: Optional selected property name for exact slots.
        source_layer_identifier: Explicit source package when structure is indeterminate.
        can_edit: Optional host policy for edit locks and protected layers.
        include_impact_paths: Whether to scan the whole stage for shared-site impacts.
        _declarations_cache: Optional per-operation cache for authored layer arcs.

    Returns:
        Immutable rows with mapped paths and conservative readiness states.

    Raises:
        ValueError: If ``property_name`` is not a valid namespaced identifier.
    """
    prim = _valid_prim(stage, prim_path)
    if property_name is not None and not Sdf.Path.IsValidNamespacedIdentifier(property_name):
        raise ValueError(f"Invalid property name: {property_name}")
    structure = AssetStructureDetector().inspect(stage, prim_path)
    source = _source_layer(stage, prim, source_layer_identifier)
    if source is None:
        return ()
    if _declarations_cache is None:
        declarations = _declarations(source)
    else:
        if source.identifier not in _declarations_cache:
            _declarations_cache[source.identifier] = _declarations(source)
        declarations = _declarations_cache[source.identifier]
    roles: dict[str, str] = {source.identifier: "interface"}
    if structure.status == Eligibility.ELIGIBLE and structure.source_layer_identifier == source.identifier:
        roles[structure.base_layer_identifier] = "base"
        roles.update(dict.fromkeys(structure.engine_layer_identifiers, "engine"))
        roles.update(dict.fromkeys(structure.shared_layer_identifiers, "shared"))
        base = Sdf.Layer.Find(structure.base_layer_identifier)
        if base is not None:
            for subpath in base.subLayerPaths:
                _, candidate = _resolve_declared_layer(base, subpath)
                if candidate is None:
                    continue
                descendants = {
                    identifier
                    for nested in candidate.subLayerPaths
                    for identifier, _ in (_resolve_declared_layer(candidate, nested),)
                }
                if descendants.intersection(structure.shared_layer_identifiers):
                    roles[candidate.identifier] = "robot"
    for item in declarations:
        roles.setdefault(item.identifier, item.role)
    index = prim.GetPrimIndex()
    if index is not None and index.IsValid():
        for node in _walk_nodes(index.rootNode):
            tree = node.layerStack.layerTree
            if tree is not None:
                for layer in _walk_layer_tree(tree):
                    roles.setdefault(layer.identifier, "unknown")
    details: dict[str, list[_Declaration]] = {}
    for item in declarations:
        details.setdefault(item.identifier, []).append(item)
    used = {layer.identifier for layer in stage.GetUsedLayers()}
    muted = set(stage.GetMutedLayers())
    rows: list[DestinationSite] = []
    for identifier, role in roles.items():
        layer = Sdf.Layer.Find(identifier)
        declaration = details.get(identifier, [])
        variant_set = next((item.variant_set for item in declaration if item.variant_set), "")
        variant_name = next((item.variant_name for item in declaration if item.variant_name), "")
        if layer is None:
            rows.append(
                DestinationSite(
                    identifier,
                    role,
                    prim_path,
                    "",
                    "missing",
                    False,
                    "Declared layer is missing",
                    variant_set=variant_set,
                    variant_name=variant_name,
                )
            )
            continue
        if identifier in muted:
            state, path, reason = "muted", "", "Layer is muted"
        elif identifier not in used:
            selected = prim.GetVariantSet(variant_set).GetVariantSelection() if variant_set else ""
            unloaded = bool(variant_set and selected == variant_name and not prim.IsLoaded())
            state = "unloaded" if unloaded else "inactive"
            path, reason = (
                "",
                "Payload is unloaded" if unloaded else "Layer has no active composition mapping",
            )
        else:
            matches = _target_nodes(prim, layer)
            preferred = _preferred_active_match(matches)
            if not matches:
                state, path, reason = "unmapped", "", "No mapping for this occurrence"
            elif preferred is None:
                state, path, reason = (
                    "ambiguous",
                    "",
                    "Layer has multiple mapped composition sites",
                )
            else:
                node, mapped = preferred
                path = str(mapped)
                state = "active" if layer.GetPrimAtPath(mapped) is not None else "empty"
                reason = "" if state == "active" else "No prim spec exists at this mapped site"
        writable = state in {"active", "empty"} and layer.permissionToEdit and (can_edit is None or can_edit(layer))
        if state in {"active", "empty"} and not writable:
            state, reason = "locked", "Layer is not editable under the current policy"
        spec_property_path = str(Sdf.Path(path).AppendProperty(property_name)) if path and property_name else ""
        has_prim = bool(path and layer.GetPrimAtPath(path) is not None)
        has_property = bool(spec_property_path and layer.GetPropertyAtPath(spec_property_path) is not None)
        rows.append(
            DestinationSite(
                identifier,
                role,
                prim_path,
                path,
                state,
                bool(writable),
                reason,
                spec_property_path=spec_property_path,
                arc_type=str(matches[0][0].arcType) if path and state in {"active", "empty", "locked"} else "",
                variant_set=variant_set,
                variant_name=variant_name,
                has_prim_spec=has_prim,
                has_property_spec=has_property,
                impact_paths=_impact_paths(stage, layer, path) if path and include_impact_paths else (),
            )
        )
    return tuple(rows)
