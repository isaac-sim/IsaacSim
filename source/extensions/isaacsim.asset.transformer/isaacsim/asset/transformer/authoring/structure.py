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

"""Read-only recognition of direct and referenced Isaac Sim asset structure."""

from __future__ import annotations

import posixpath
from dataclasses import dataclass
from enum import Enum
from urllib.parse import urlsplit, urlunsplit

from isaacsim.asset.transformer.authoring.inspection import _valid_prim, _walk_layer_tree, _walk_nodes
from pxr import Sdf, Usd

__all__ = ["AssetStructure", "AssetStructureDetector", "Eligibility"]


class Eligibility(str, Enum):
    """Whether a selected occurrence qualifies for profile-guided Save."""

    ELIGIBLE = "eligible"
    LEGACY = "legacy"
    INDETERMINATE = "indeterminate"


@dataclass(frozen=True, slots=True)
class AssetStructure:
    """A source default prim and its authored base and physics connections."""

    status: Eligibility
    reason: str
    composed_root_path: str
    source_layer_identifier: str
    source_default_prim_path: str
    base_layer_identifier: str
    physics_variant_set: str
    physics_options: tuple[str, ...]
    physics_selection: str | None
    payload_loaded: bool
    engine_layer_identifiers: tuple[str, ...]
    shared_layer_identifiers: tuple[str, ...]


def _unqualified(reason: str, status: Eligibility = Eligibility.LEGACY) -> AssetStructure:
    return AssetStructure(status, reason, "", "", "", "", "", (), None, False, (), ())


def _arc_items(list_op: object) -> tuple[object, ...]:
    if list_op.isExplicit:
        return tuple(list_op.explicitItems)
    return tuple(list_op.prependedItems) + tuple(list_op.addedItems) + tuple(list_op.appendedItems)


def _resolve(source: Sdf.Layer, asset_path: str, *, open_missing: bool = True) -> Sdf.Layer | None:
    if not asset_path:
        return None
    # A resolver may return an unanchored relative path while a remote server is
    # temporarily unavailable. Already loaded layers still provide valid read-only
    # composition evidence; persistence separately requires a fresh revision read.
    anchor = urlsplit(source.identifier)
    asset = urlsplit(asset_path)
    if anchor.scheme and anchor.netloc and not asset.scheme and not asset.netloc:
        path = posixpath.normpath(posixpath.join(posixpath.dirname(anchor.path), asset.path))
        identifier = urlunsplit((anchor.scheme, anchor.netloc, path, asset.query, asset.fragment))
        cached = Sdf.Layer.Find(identifier)
        if cached is not None:
            return cached
    try:
        if open_missing:
            return Sdf.Layer.FindOrOpenRelativeToLayer(source, asset_path)
        return Sdf.Layer.FindRelativeToLayer(source, asset_path)
    except Exception:
        return None


def _resolve_arc(source: Sdf.Layer, arc: object) -> Sdf.Layer | None:
    layer = _resolve(source, arc.assetPath)
    if layer is None:
        return None
    target_path = arc.primPath or (
        Sdf.Path.absoluteRootPath.AppendChild(layer.defaultPrim) if layer.defaultPrim else Sdf.Path.emptyPath
    )
    return layer if not target_path.isEmpty and layer.GetPrimAtPath(target_path) is not None else None


def _has_physics_evidence(layer: Sdf.Layer) -> bool:
    """Check authored properties or applied APIs, not the layer's file name.

    Args:
        layer: Candidate physics layer.

    Returns:
        Whether authored physics names or APIs are present.
    """
    pending = list(layer.rootPrims)
    while pending:
        prim = pending.pop()
        if any(
            str(name).startswith(("physics:", "physx", "mjc", "newton:"))
            for name in (prop.name for prop in prim.properties)
        ):
            return True
        schemas = prim.GetInfo("apiSchemas")
        if isinstance(schemas, Sdf.TokenListOp) and any(
            str(token).startswith(("Physics", "Physx", "Mjc", "Newton")) for token in _arc_items(schemas)
        ):
            return True
        pending.extend(prim.nameChildren.values())
    return False


def _shared_layers(engine: Sdf.Layer) -> tuple[set[str], bool, bool]:
    identifiers: set[str] = set()
    evidence = False
    unresolved = False
    for path in engine.subLayerPaths:
        shared = _resolve(engine, path)
        if shared is None:
            unresolved = True
            continue
        identifiers.add(shared.identifier)
        evidence |= _has_physics_evidence(shared)
    return identifiers, evidence, unresolved


def _source_candidates(prim: Usd.Prim) -> tuple[tuple[Sdf.Layer, str], ...]:
    index = prim.GetPrimIndex()
    if index is None or not index.IsValid():
        return ()
    found: dict[tuple[str, str], tuple[Sdf.Layer, str]] = {}
    for node in _walk_nodes(index.rootNode):
        tree = node.layerStack.layerTree
        if tree is None:
            continue
        for layer in _walk_layer_tree(tree):
            default_name = layer.defaultPrim if layer is not None else ""
            if not default_name:
                continue
            default_path = Sdf.Path.absoluteRootPath.AppendChild(default_name)
            if layer.GetPrimAtPath(default_path) is None:
                continue
            target = Usd.EditTarget(layer, node)
            mapped = target.MapToSpecPath(prim.GetPath())
            if mapped.isEmpty or not mapped.HasPrefix(default_path):
                continue
            scene_root = target.GetMapFunction().MapSourceToTarget(default_path)
            if scene_root.isEmpty:
                continue
            found[(layer.identifier, str(scene_root))] = (layer, str(scene_root))
    return tuple(found.values())


def _inspect_source(layer: Sdf.Layer, composed_root: str, stage: Usd.Stage) -> AssetStructure:
    default_path = Sdf.Path.absoluteRootPath.AppendChild(layer.defaultPrim)
    spec = layer.GetPrimAtPath(default_path)
    if spec is None:
        return _unqualified("Source default prim is missing", Eligibility.INDETERMINATE)
    references = [ref for ref in _arc_items(spec.referenceList) if ref.assetPath]
    if not references:
        return _unqualified("Source default prim has no authored base reference")
    resolved_refs: list[Sdf.Layer] = []
    for ref in references:
        target = _resolve_arc(layer, ref)
        if target is None:
            return _unqualified("Authored reference target cannot be resolved", Eligibility.INDETERMINATE)
        resolved_refs.append(target)
    # Robot/shared support layers already supplied by a direct reference are
    # not alternative physics engines merely because a variant repeats them.
    reference_sublayers: set[str] = set()
    pending = list(resolved_refs)
    visited: set[str] = set()
    while pending:
        reference = pending.pop()
        if reference.identifier in visited:
            continue
        visited.add(reference.identifier)
        for path in reference.subLayerPaths:
            child = _resolve(reference, path)
            if child is not None:
                reference_sublayers.add(child.identifier)
                pending.append(child)
    variant_engines: dict[str, list[Sdf.Layer]] = {}
    options_by_set: dict[str, tuple[str, ...]] = {}
    for set_name, variant_set in spec.variantSets.items():
        # Sdf variants is a sequence-like proxy: iterating it uses integer
        # indices, while its keys() enumerates authored variant names.
        options = tuple(sorted(str(name) for name in variant_set.variants.keys()))  # noqa: SIM118
        engines: list[Sdf.Layer] = []
        unresolved_options: set[str] = set()
        root_prim = stage.GetPrimAtPath(composed_root)
        selected_option = root_prim.GetVariantSet(str(set_name)).GetVariantSelection() if root_prim else ""
        physics_evidence = False
        unresolved_shared = False
        for option in options:
            variant = variant_set.variants[option]
            arcs = _arc_items(variant.primSpec.payloadList) + _arc_items(variant.primSpec.referenceList)
            for arc in arcs:
                if not arc.assetPath:
                    continue
                engine = _resolve_arc(layer, arc)
                if engine is None:
                    unresolved_options.add(option)
                    continue
                if engine.subLayerPaths and engine.identifier not in reference_sublayers:
                    engines.append(engine)
                    _, evidence, unresolved = _shared_layers(engine)
                    physics_evidence |= evidence or _has_physics_evidence(engine)
                    unresolved_shared |= unresolved
        # Layer counts also describe configuration/LOD variants. Require authored
        # physics evidence before treating their sublayers as engine structure.
        # Missing unselected options must not hide edits destined for resolved
        # layers. Require independent physics evidence; a set name alone cannot
        # qualify a broken asset, and an unresolved selected option still blocks.
        physics_candidate = physics_evidence or str(set_name).casefold() == "physics"
        if (
            physics_candidate
            and unresolved_options
            and (selected_option in unresolved_options or not engines or not physics_evidence)
        ):
            return _unqualified("Physics variant target cannot be resolved", Eligibility.INDETERMINATE)
        if physics_candidate and unresolved_shared:
            return _unqualified("Physics shared sublayer cannot be resolved", Eligibility.INDETERMINATE)
        if engines and physics_evidence:
            variant_engines[str(set_name)] = engines
            options_by_set[str(set_name)] = options
    physics_set = ""
    selected_variant_engines: list[Sdf.Layer] = []
    if variant_engines:
        if len(variant_engines) > 1:
            return _unqualified("Multiple physics-like variant sets are ambiguous", Eligibility.INDETERMINATE)
        physics_set = next(iter(variant_engines))
        selected_variant_engines = variant_engines[physics_set]
    candidate_engines = {engine.identifier: engine for engine in selected_variant_engines}
    if not variant_engines:
        for target in resolved_refs:
            if not target.subLayerPaths:
                continue
            shared, evidence, unresolved = _shared_layers(target)
            if unresolved:
                return _unqualified("Direct physics sublayer cannot be resolved", Eligibility.INDETERMINATE)
            if shared and evidence:
                candidate_engines[target.identifier] = target
    if not candidate_engines:
        return _unqualified("No physics reference or variant payload structure")
    base_refs = [target for target in resolved_refs if target.identifier not in candidate_engines]
    if len(base_refs) != 1:
        return _unqualified("Base reference is absent or ambiguous", Eligibility.INDETERMINATE)
    shared_sets: list[set[str]] = []
    any_evidence = False
    for engine in candidate_engines.values():
        shared, evidence, unresolved = _shared_layers(engine)
        if unresolved:
            return _unqualified("Physics shared sublayer cannot be resolved", Eligibility.INDETERMINATE)
        if shared:
            shared_sets.append(shared)
            any_evidence |= evidence
    common_shared = set.intersection(*shared_sets) if shared_sets else set()
    if not common_shared or not any_evidence:
        return _unqualified("Physics engines lack a validated shared sublayer")
    root_prim = stage.GetPrimAtPath(composed_root)
    selection = root_prim.GetVariantSet(physics_set).GetVariantSelection() if root_prim and physics_set else ""
    return AssetStructure(
        status=Eligibility.ELIGIBLE,
        reason="Authored base and physics composition found",
        composed_root_path=composed_root,
        source_layer_identifier=layer.identifier,
        source_default_prim_path=str(default_path),
        base_layer_identifier=base_refs[0].identifier,
        physics_variant_set=physics_set,
        physics_options=options_by_set.get(physics_set, ()),
        physics_selection=selection or None,
        payload_loaded=bool(root_prim and root_prim.IsLoaded()),
        engine_layer_identifiers=tuple(candidate_engines),
        shared_layer_identifiers=tuple(sorted(common_shared)),
    )


class AssetStructureDetector:
    """Inspect authored source layers for Save eligibility without stage mutation."""

    def inspect(self, stage: Usd.Stage, prim_path: str) -> AssetStructure:
        """Qualify one selected occurrence through source default-prim arcs.

        Args:
            stage: Current stage, including any references to source assets.
            prim_path: Absolute composed prim path inside the candidate asset.

        Returns:
            Eligibility and authored source connection details.
        """
        prim = _valid_prim(stage, prim_path)
        eligible: list[AssetStructure] = []
        indeterminate: list[AssetStructure] = []
        for layer, root in _source_candidates(prim):
            result = _inspect_source(layer, root, stage)
            if result.status == Eligibility.ELIGIBLE:
                eligible.append(result)
            elif result.status == Eligibility.INDETERMINATE:
                indeterminate.append(result)
        if len(eligible) > 1:
            return _unqualified(
                "Multiple eligible source default prims map to this occurrence", Eligibility.INDETERMINATE
            )
        if eligible:
            return eligible[0]
        if indeterminate:
            return indeterminate[0]
        return _unqualified("No eligible source default-prim structure")
