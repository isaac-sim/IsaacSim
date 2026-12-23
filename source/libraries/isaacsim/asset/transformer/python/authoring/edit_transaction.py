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

"""Explicit, mapped USD property edits with conservative undo and rollback.

The prototype's direct Sdf edits informed this portable implementation. Source:
NVIDIA ``isaacsim.util.layer_stack.value_editing`` at
85894da8e1fca0cef92bd575b54b73455cf7fe2c, Apache-2.0.
"""

from __future__ import annotations

import hashlib
import threading
import weakref
from collections.abc import Callable
from dataclasses import dataclass

from isaacsim.asset.transformer.authoring.inspection import (
    _valid_prim,
    _walk_layer_tree,
    _walk_nodes,
)
from isaacsim.asset.transformer.authoring.value_codec import (
    ValueEditError,
    format_edit_value,
    parse_path_list_text,
    parse_value_text,
)
from isaacsim.common.exceptions import IsaacSimException
from pxr import Sdf, Tf, Usd

__all__ = [
    "ClearOpinionPlan",
    "EditConflictError",
    "EditPlan",
    "EditUndo",
    "commit_clear_property_opinion",
    "commit_property_edit",
    "plan_clear_property_opinion",
    "plan_property_edit",
    "read_property_edit_value",
    "get_property_edit_list_mode",
]


class EditConflictError(IsaacSimException, RuntimeError):
    """An edit target, permission, or source state changed after planning."""


@dataclass(frozen=True, slots=True)
class EditPlan:
    """A single mapped property field edit against a specific layer revision."""

    composed_prim_path: str
    property_name: str
    layer_identifier: str
    spec_property_path: str
    kind: str
    list_mode: str
    text: str
    mapped_targets: tuple[str, ...]
    before_layer_digest: str
    context_digest: str
    before_value_text: str
    proposed_value_text: str


@dataclass(frozen=True, slots=True)
class ClearOpinionPlan:
    """An exact property spec to remove from one mapped layer site."""

    composed_prim_path: str
    property_name: str
    layer_identifier: str
    spec_property_path: str
    kind: str
    authored_fields: tuple[str, ...]
    before_layer_digest: str
    context_digest: str


@dataclass(frozen=True, slots=True)
class EditUndo:
    """Exact layer snapshots guarded against intervening changes.

    This conservative undo rejects any intervening layer edit, including one to
    an unrelated field. It therefore never overwrites that later edit silently.
    """

    layer_identifier: str
    before_layer_text: str
    after_layer_text: str

    def undo(self, layer: Sdf.Layer, *, can_edit: Callable[[Sdf.Layer], bool] | None = None) -> None:
        """Restore the full before-image if the committed image is current.

        Args:
            layer: Layer to restore.
            can_edit: Optional host policy for locks and protected sources.
        """
        _restore_checked(
            layer,
            self.layer_identifier,
            self.after_layer_text,
            self.before_layer_text,
            can_edit,
        )

    def redo(self, layer: Sdf.Layer, *, can_edit: Callable[[Sdf.Layer], bool] | None = None) -> None:
        """Restore the committed image if the before-image is current.

        Args:
            layer: Layer to restore.
            can_edit: Optional host policy for locks and protected sources.
        """
        _restore_checked(
            layer,
            self.layer_identifier,
            self.before_layer_text,
            self.after_layer_text,
            can_edit,
        )


def _digest(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


_layer_digest_lock = threading.RLock()
_layer_revisions: weakref.WeakKeyDictionary[Sdf.Layer, int] = weakref.WeakKeyDictionary()
_clean_layer_digests: weakref.WeakKeyDictionary[Sdf.Layer, tuple[int, str]] = weakref.WeakKeyDictionary()
_stage_layer_handles: weakref.WeakKeyDictionary[Usd.Stage, tuple[Sdf.Layer, ...]] = weakref.WeakKeyDictionary()
_layer_change_notices: tuple[object, ...] = ()


def _on_layers_did_change(notice: Sdf.Notice.LayersDidChange, _sender: object) -> None:
    """Invalidate only the layers named by a USD authoring notice.

    Args:
        notice: USD notice identifying layers whose authored content changed.
        _sender: Unused global notice sender.
    """
    with _layer_digest_lock:
        for layer in notice.GetLayers():
            _layer_revisions[layer] = _layer_revisions.get(layer, 0) + 1
            _clean_layer_digests.pop(layer, None)


def _on_layer_content_replaced(_notice: object, sender: object) -> None:
    """Invalidate a reloaded or replaced clean layer even without an edit notice.

    Args:
        _notice: USD content replacement or reload notice.
        sender: Layer whose content was replaced.
    """
    if not isinstance(sender, Sdf.Layer):
        return
    with _layer_digest_lock:
        _layer_revisions[sender] = _layer_revisions.get(sender, 0) + 1
        _clean_layer_digests.pop(sender, None)


def _ensure_layer_change_notice() -> None:
    """Keep authored-change and content-replacement notices alive."""
    global _layer_change_notices
    with _layer_digest_lock:
        if not _layer_change_notices:
            _layer_change_notices = (
                Tf.Notice.RegisterGlobally(Sdf.Notice.LayersDidChange, _on_layers_did_change),
                Tf.Notice.RegisterGlobally(Sdf.Notice.LayerDidReloadContent, _on_layer_content_replaced),
                Tf.Notice.RegisterGlobally(Sdf.Notice.LayerDidReplaceContent, _on_layer_content_replaced),
            )


def _layer_digest(layer: Sdf.Layer) -> str:
    """Hash exact authored text, reusing only unchanged clean layer digests.

    Dirty layers are serialized every time. This also keeps reads inside a
    caller's open ``Sdf.ChangeBlock`` safe: its change notice is deferred, but
    an authored mutation marks the layer dirty immediately.

    Args:
        layer: Layer whose complete authored content must be fingerprinted.

    Returns:
        SHA-256 of the current authored layer text.

    Raises:
        EditConflictError: If the layer keeps changing while it is fingerprinted.
    """
    _ensure_layer_change_notice()
    for _ in range(3):
        with _layer_digest_lock:
            revision = _layer_revisions.get(layer, 0)
            cached = _clean_layer_digests.get(layer) if not layer.dirty else None
            if cached is not None and cached[0] == revision:
                return cached[1]
        digest = _digest(layer.ExportToString())
        with _layer_digest_lock:
            if _layer_revisions.get(layer, 0) == revision:
                if not layer.dirty:
                    _clean_layer_digests[layer] = (revision, digest)
                return digest
    raise EditConflictError(f"Layer changed while fingerprinting: {layer.identifier}")


def _layer_context_token(layer: Sdf.Layer) -> tuple[str, str | int, int]:
    """Fingerprint live clean-layer identity cheaply and dirty content exactly.

    USD notices track edits, reloads, and replacements of clean layers. A dirty
    layer is serialized because its notice may be deferred by ``Sdf.ChangeBlock``.
    No resolver reads or whole-layer export are needed for a clean remote layer.

    Args:
        layer: One layer used by the current stage composition.

    Returns:
        Kind, exact dirty digest or wrapper identity, and notice revision.

    Raises:
        EditConflictError: If the layer keeps changing while its context is fingerprinted.
    """
    _ensure_layer_change_notice()
    for _ in range(3):
        with _layer_digest_lock:
            revision = _layer_revisions.get(layer, 0)
            dirty = layer.dirty
        if dirty:
            digest = _layer_digest(layer)
            with _layer_digest_lock:
                if _layer_revisions.get(layer, 0) == revision and layer.dirty:
                    return ("dirty", digest, revision)
        else:
            with _layer_digest_lock:
                if _layer_revisions.get(layer, 0) == revision and not layer.dirty:
                    return ("clean", id(layer), revision)
    raise EditConflictError(f"Layer changed while fingerprinting: {layer.identifier}")


def _context_digest(stage: Usd.Stage) -> str:
    """Fingerprint live composition and load state without remote serialization.

    Callers must plan and commit outside their own open ``Sdf.ChangeBlock``.
    USD defers layer notices until that block exits; an edit followed by Save
    inside the block can also clear the dirty fallback before notice delivery.
    Touched edit layers are independently guarded by exact before-images.

    Args:
        stage: Stage whose composition state must remain stable.

    Returns:
        Stable digest for the current layers, load set, and mute set.
    """
    used_layers = tuple(stage.GetUsedLayers())
    # USD stage ownership alone does not retain Python Sdf.Layer wrappers. Keep
    # their weak-cache keys alive only for the lifetime of this stage wrapper.
    with _layer_digest_lock:
        _stage_layer_handles[stage] = used_layers
    layers = sorted((layer.identifier, _layer_context_token(layer)) for layer in used_layers)
    state = repr(
        (
            layers,
            sorted(str(path) for path in stage.GetLoadSet()),
            sorted(stage.GetMutedLayers()),
        )
    )
    return _digest(state)


def _restore_checked(
    layer: Sdf.Layer,
    identifier: str,
    expected: str,
    replacement: str,
    can_edit: Callable[[Sdf.Layer], bool] | None,
) -> None:
    if layer.identifier != identifier or layer.ExportToString() != expected:
        raise EditConflictError("Layer changed since this edit; undo or redo needs review")
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError("Layer is not editable")
    if not layer.ImportFromString(replacement):
        raise EditConflictError("Could not restore layer snapshot")


def _target_nodes(prim: Usd.Prim, layer: Sdf.Layer) -> list[tuple[object, Sdf.Path]]:
    """Find the nearest active Pcp nodes mapping this prim into a layer.

    A composed child can exist through another arc while its destination layer
    has no child spec. Its nearest active ancestor still supplies the exact USD
    mapping needed to create that child at commit time.

    Args:
        prim: Composed prim to map.
        layer: Candidate destination layer.

    Returns:
        Nodes and mapped paths at the nearest mapped ancestor depth.
    """
    current = prim
    while current and current.IsValid() and current.GetPath() != Sdf.Path.absoluteRootPath:
        index = current.GetPrimIndex()
        matches: list[tuple[object, Sdf.Path]] = []
        if index is not None and index.IsValid():
            for node in _walk_nodes(index.rootNode):
                tree = node.layerStack.layerTree
                if tree is None or not any(
                    candidate.identifier == layer.identifier for candidate in _walk_layer_tree(tree)
                ):
                    continue
                mapped = Usd.EditTarget(layer, node).MapToSpecPath(prim.GetPath())
                if not mapped.isEmpty and mapped.IsAbsolutePath():
                    matches.append((node, mapped))
        if matches:
            return matches
        current = current.GetParent()
    return []


def _one_target(prim: Usd.Prim, layer: Sdf.Layer, spec_prim_path: str | None = None) -> tuple[object, Sdf.Path]:
    matches = _target_nodes(prim, layer)
    if spec_prim_path is not None:
        matches = [(node, path) for node, path in matches if str(path) == spec_prim_path]
    if len(matches) != 1:
        raise EditConflictError(f"Expected one mapped occurrence in {layer.identifier}; found {len(matches)}")
    return matches[0]


def _map_targets(stage: Usd.Stage, node: object, layer: Sdf.Layer, text: str) -> tuple[str, ...]:
    mapped: list[str] = []
    target = Usd.EditTarget(layer, node)
    for composed in parse_path_list_text(text):
        spec_path = target.MapToSpecPath(composed)
        if spec_path.isEmpty or not spec_path.IsAbsolutePath():
            raise ValueEditError(f"Target cannot map into destination layer: {composed}")
        if not stage.GetPrimAtPath(composed.GetPrimPath()):
            raise ValueEditError(f"Target does not exist in the composed stage: {composed}")
        mapped.append(str(spec_path.StripAllVariantSelections()))
    return tuple(mapped)


def _get_layer(stage: Usd.Stage, identifier: str) -> Sdf.Layer:
    if not identifier:
        raise ValueError("A destination layer identifier is required")
    layer = Sdf.Layer.Find(identifier)
    if layer is None or layer not in stage.GetUsedLayers():
        raise EditConflictError(f"Layer is not in the supplied stage: {identifier}")
    return layer


def get_property_edit_list_mode(
    stage: Usd.Stage,
    prim_path: str,
    property_name: str,
    layer_identifier: str,
    *,
    target_spec_prim_path: str | None = None,
) -> str:
    """Choose an authored relationship sublist without flattening composition.

    Multiple nonempty sublists remain separate; the first is selected for
    editing and the caller may choose another mode explicitly.

    Args:
        stage: Current composed stage.
        prim_path: Selected composed prim path.
        property_name: Selected property name.
        layer_identifier: Exact layer containing the opinion.
        target_spec_prim_path: Exact mapped prim site, including variants.

    Returns:
        Explicit for attributes or explicit lists; otherwise the first authored mode.

    Raises:
        ValueEditError: If no editable relationship target operation exists.
    """
    prim = _valid_prim(stage, prim_path)
    layer = _get_layer(stage, layer_identifier)
    _, mapped = _one_target(prim, layer, target_spec_prim_path)
    spec = layer.GetPropertyAtPath(mapped.AppendProperty(property_name))
    if isinstance(spec, Sdf.AttributeSpec):
        return "explicit"
    if isinstance(spec, Sdf.RelationshipSpec) and spec.HasInfo("targetPaths"):
        if spec.targetPathList.isExplicit:
            return "explicit"
        for mode in ("prepended", "appended", "added", "deleted", "ordered"):
            if getattr(spec.targetPathList, f"{mode}Items"):
                return mode
    raise ValueEditError("This layer has no authored relationship target operation")


def read_property_edit_value(
    stage: Usd.Stage,
    prim_path: str,
    property_name: str,
    layer_identifier: str,
    *,
    target_spec_prim_path: str | None = None,
    list_mode: str = "explicit",
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> str:
    """Read one authored opinion as editable text without resolving weaker values.

    Relationship targets are translated back into the composed occurrence so
    the text can round-trip through ``plan_property_edit``. Unsupported fields
    are rejected instead of silently initializing from the composed value.

    Args:
        stage: Current composed stage.
        prim_path: Selected composed prim path.
        property_name: Selected property name.
        layer_identifier: Exact layer supplying the local opinion.
        target_spec_prim_path: Exact mapped prim site, including variants.
        list_mode: Relationship sublist to initialize.
        can_edit: Optional host policy for locks or protected sources.

    Returns:
        Typed text for the local opinion, in the composed namespace.

    Raises:
        EditConflictError: If the layer is protected or its mapping is ambiguous.
        ValueEditError: If the local opinion cannot safely use the typed editor.
    """
    prim = _valid_prim(stage, prim_path)
    layer = _get_layer(stage, layer_identifier)
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError(f"Layer is not editable: {layer_identifier}")
    node, mapped_prim = _one_target(prim, layer, target_spec_prim_path)
    spec = layer.GetPropertyAtPath(mapped_prim.AppendProperty(property_name))
    if isinstance(spec, Sdf.AttributeSpec):
        prop = prim.GetAttribute(property_name)
        if spec.GetNumTimeSamples() or spec.HasInfo("spline") or prop.GetConnections():
            raise ValueEditError("Connections, time samples and splines are read-only in typed default editing")
        if not spec.HasDefaultValue() or isinstance(spec.default, Sdf.ValueBlock):
            raise ValueEditError("This layer has no editable default value")
        return format_edit_value(spec.default, spec.typeName)
    if not isinstance(spec, Sdf.RelationshipSpec) or not spec.HasInfo("targetPaths"):
        raise ValueEditError("This layer has no editable authored opinion")
    modes = {"explicit", "added", "prepended", "appended", "deleted", "ordered"}
    if list_mode not in modes:
        raise ValueEditError(f"Unsupported relationship list operation: {list_mode}")
    operation = spec.targetPathList
    if operation.isExplicit != (list_mode == "explicit"):
        raise ValueEditError(
            "Select the authored relationship list operation; explicit replacement changes list semantics"
        )
    paths = getattr(operation, f"{list_mode}Items")
    composed = []
    for path in paths:
        local = path.MakeAbsolutePath(mapped_prim.StripAllVariantSelections()).StripAllVariantSelections()
        mapped = node.mapToRoot.MapSourceToTarget(local)
        if mapped.isEmpty or not mapped.IsAbsolutePath():
            raise ValueEditError(f"Authored target cannot map into this occurrence: {path}")
        composed.append(str(mapped))
    text = repr(composed)
    expected = tuple(
        str(p.MakeAbsolutePath(mapped_prim.StripAllVariantSelections()).StripAllVariantSelections()) for p in paths
    )
    if _map_targets(stage, node, layer, text) != expected:
        raise ValueEditError("Authored relationship targets do not round-trip through this occurrence")
    return text


def plan_property_edit(
    stage: Usd.Stage,
    prim_path: str,
    property_name: str,
    layer_identifier: str,
    text: str,
    *,
    list_mode: str = "explicit",
    target_spec_prim_path: str | None = None,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> EditPlan:
    """Validate an edit and freeze its exact destination without mutating USD.

    ``text`` for relationship edits contains composed absolute paths. Their
    destination paths are resolved through the selected Pcp occurrence.
    ``list_mode='explicit'`` replaces the complete list operation intentionally;
    other modes replace only their named authored sublist.

    Args:
        stage: Current composed stage.
        prim_path: Selected composed prim path.
        property_name: Selected property name.
        layer_identifier: Explicit destination layer identifier.
        text: Typed value or relationship path list.
        list_mode: Relationship list operation to edit.
        target_spec_prim_path: Required when a layer has multiple composition sites.
        can_edit: Optional host policy for locks or protected layers.

    Returns:
        Read-only edit plan for commit and UI preview.

    Raises:
        EditConflictError: For missing, ambiguous, or protected destinations.
        ValueEditError: For unsupported edit types or malformed values.
    """
    prim = _valid_prim(stage, prim_path)
    prop = prim.GetProperty(property_name)
    if not prop or not prop.IsValid():
        raise ValueEditError(f"Property does not exist: {prim_path}.{property_name}")
    layer = _get_layer(stage, layer_identifier)
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError(f"Layer is not editable: {layer_identifier}")
    node, mapped_prim = _one_target(prim, layer, target_spec_prim_path)
    spec_path = mapped_prim.AppendProperty(property_name)
    existing = layer.GetPropertyAtPath(spec_path)
    if isinstance(prop, Usd.Attribute):
        if existing is not None and not isinstance(existing, Sdf.AttributeSpec):
            raise EditConflictError(f"Destination property kind differs: {spec_path}")
        if prop.GetConnections() or (existing is not None and existing.GetNumTimeSamples()):
            raise ValueEditError("Connections and time samples are read-only in typed default editing")
        value = parse_value_text(text, prop.GetTypeName())
        kind = "attribute"
        mapped_targets: tuple[str, ...] = ()
        proposed = repr(value)
        before = repr(existing.default) if existing is not None and existing.HasDefaultValue() else "<no default>"
    elif isinstance(prop, Usd.Relationship):
        if list_mode not in {
            "explicit",
            "added",
            "prepended",
            "appended",
            "deleted",
            "ordered",
        }:
            raise ValueEditError(f"Unsupported relationship list operation: {list_mode}")
        if existing is not None and not isinstance(existing, Sdf.RelationshipSpec):
            raise EditConflictError(f"Destination property kind differs: {spec_path}")
        if existing is not None and existing.targetPathList.isExplicit and list_mode != "explicit":
            raise ValueEditError("An explicit target list requires explicit replacement")
        mapped_targets = _map_targets(stage, node, layer, text)
        kind = "relationship"
        before = str(existing.targetPathList) if existing is not None else "<no target list>"
        proposed = f"{list_mode}: {list(mapped_targets)!r}"
    else:
        raise ValueEditError(f"Unsupported property kind: {property_name}")
    return EditPlan(
        composed_prim_path=str(prim.GetPath()),
        property_name=property_name,
        layer_identifier=layer_identifier,
        spec_property_path=str(spec_path),
        kind=kind,
        list_mode=list_mode,
        text=text,
        mapped_targets=mapped_targets,
        before_layer_digest=_digest(layer.ExportToString()),
        context_digest=_context_digest(stage),
        before_value_text=before,
        proposed_value_text=proposed,
    )


def commit_property_edit(
    stage: Usd.Stage,
    plan: EditPlan,
    *,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> EditUndo:
    """Commit a validated property edit or restore the entire touched layer.

    The layer is not saved. The caller owns persistence and host undo-stack
    integration. Any exception during mutation restores the pre-edit layer text.

    Args:
        stage: Current composed stage.
        plan: Prepared edit from ``plan_property_edit``.
        can_edit: Optional host policy, rechecked immediately before mutation.

    Returns:
        Guarded undo and redo data.

    Raises:
        EditConflictError: If the reviewed destination or composition changes before or during the edit.
    """
    layer = _get_layer(stage, plan.layer_identifier)
    before = layer.ExportToString()
    if _digest(before) != plan.before_layer_digest or _context_digest(stage) != plan.context_digest:
        raise EditConflictError("Destination layer changed since preview")
    prim = _valid_prim(stage, plan.composed_prim_path)
    prop = prim.GetProperty(plan.property_name)
    if not prop or not prop.IsValid():
        raise EditConflictError("Property disappeared since preview")
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError("Destination layer is no longer editable")
    node, mapped_prim = _one_target(prim, layer, Sdf.Path(plan.spec_property_path).GetParentPath().pathString)
    spec_path = mapped_prim.AppendProperty(plan.property_name)
    if str(spec_path) != plan.spec_property_path:
        raise EditConflictError("Composition mapping changed since preview")
    if plan.kind == "attribute":
        if not isinstance(prop, Usd.Attribute) or prop.GetConnections():
            raise EditConflictError("Attribute type or connections changed since preview")
        value = parse_value_text(plan.text, prop.GetTypeName())
    elif plan.kind == "relationship":
        if not isinstance(prop, Usd.Relationship):
            raise EditConflictError("Relationship type changed since preview")
        if _map_targets(stage, node, layer, plan.text) != plan.mapped_targets:
            raise EditConflictError("Relationship target mapping changed since preview")
    else:
        raise EditConflictError(f"Unsupported edit kind: {plan.kind}")
    try:
        with Sdf.ChangeBlock():
            parent = layer.GetPrimAtPath(mapped_prim)
            if parent is None:
                parent = Sdf.CreatePrimInLayer(layer, mapped_prim)
                if parent is None:
                    raise EditConflictError("Could not create destination prim spec")
            if plan.kind == "attribute":
                spec = layer.GetAttributeAtPath(spec_path)
                if spec is None:
                    spec = Sdf.AttributeSpec(
                        parent,
                        plan.property_name,
                        prop.GetTypeName(),
                        Sdf.VariabilityVarying,
                        prop.IsCustom(),
                    )
                if spec.GetNumTimeSamples() > 0:
                    raise EditConflictError("Destination gained time samples")
                spec.default = value
            else:
                spec = layer.GetRelationshipAtPath(spec_path)
                if spec is None:
                    spec = Sdf.RelationshipSpec(parent, plan.property_name, prop.IsCustom())
                paths = [Sdf.Path(path) for path in plan.mapped_targets]
                if plan.list_mode == "explicit":
                    spec.targetPathList.ClearEditsAndMakeExplicit()
                    spec.targetPathList.explicitItems = paths
                else:
                    setattr(spec.targetPathList, f"{plan.list_mode}Items", paths)
    except Exception:
        layer.ImportFromString(before)
        raise
    return EditUndo(layer.identifier, before, layer.ExportToString())


def plan_clear_property_opinion(
    stage: Usd.Stage,
    prim_path: str,
    property_name: str,
    layer_identifier: str,
    *,
    target_spec_prim_path: str | None = None,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> ClearOpinionPlan:
    """Preview deletion of one exact mapped property spec from a layer.

    The selected layer loses the complete local attribute or relationship
    spec, including values, metadata and connections. Weaker opinions remain
    available through composition; sibling properties are untouched.

    Args:
        stage: Current composed stage.
        prim_path: Selected composed prim path.
        property_name: Selected property name.
        layer_identifier: Exact layer identifier containing the opinion.
        target_spec_prim_path: Exact mapped prim site if occurrences are ambiguous.
        can_edit: Optional host policy for locks and protected layers.

    Returns:
        Immutable preview identifying the spec and its authored fields.

    Raises:
        EditConflictError: If the mapping or permission is invalid.
        ValueEditError: If the layer has no matching property spec here.
    """
    prim = _valid_prim(stage, prim_path)
    prop = prim.GetProperty(property_name)
    if not prop or not prop.IsValid():
        raise ValueEditError(f"Property does not exist: {prim_path}.{property_name}")
    layer = _get_layer(stage, layer_identifier)
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError(f"Layer is not editable: {layer_identifier}")
    _, mapped_prim = _one_target(prim, layer, target_spec_prim_path)
    spec_path = mapped_prim.AppendProperty(property_name)
    spec = layer.GetPropertyAtPath(spec_path)
    if isinstance(prop, Usd.Attribute) and isinstance(spec, Sdf.AttributeSpec):
        kind = "attribute"
    elif isinstance(prop, Usd.Relationship) and isinstance(spec, Sdf.RelationshipSpec):
        kind = "relationship"
    else:
        raise ValueEditError(f"This layer has no matching property opinion: {spec_path}")
    fields = tuple(sorted(spec.ListInfoKeys()))
    return ClearOpinionPlan(
        composed_prim_path=str(prim.GetPath()),
        property_name=property_name,
        layer_identifier=layer_identifier,
        spec_property_path=str(spec_path),
        kind=kind,
        authored_fields=fields,
        before_layer_digest=_digest(layer.ExportToString()),
        context_digest=_context_digest(stage),
    )


def commit_clear_property_opinion(
    stage: Usd.Stage,
    plan: ClearOpinionPlan,
    *,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> EditUndo:
    """Delete the previewed local property spec and return guarded undo data.

    The layer is left unsaved for the host's persistence and undo integration.
    Mutation failures restore the exact pre-commit layer text.

    Args:
        stage: Current composed stage.
        plan: Preview returned by ``plan_clear_property_opinion``.
        can_edit: Optional host policy rechecked immediately before mutation.

    Returns:
        Exact layer before/after images with guarded undo and redo.

    Raises:
        EditConflictError: If state, mapping, or permission changed since preview.
    """
    layer = _get_layer(stage, plan.layer_identifier)
    before = layer.ExportToString()
    if _digest(before) != plan.before_layer_digest or _context_digest(stage) != plan.context_digest:
        raise EditConflictError("Destination layer changed since preview")
    prim = _valid_prim(stage, plan.composed_prim_path)
    prop = prim.GetProperty(plan.property_name)
    if not prop or not prop.IsValid():
        raise EditConflictError("Property disappeared since preview")
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError("Destination layer is no longer editable")
    _, mapped_prim = _one_target(prim, layer, Sdf.Path(plan.spec_property_path).GetParentPath().pathString)
    spec_path = mapped_prim.AppendProperty(plan.property_name)
    if str(spec_path) != plan.spec_property_path:
        raise EditConflictError("Composition mapping changed since preview")
    spec = layer.GetPropertyAtPath(spec_path)
    if plan.kind == "attribute" and isinstance(prop, Usd.Attribute) and isinstance(spec, Sdf.AttributeSpec):
        pass
    elif plan.kind == "relationship" and isinstance(prop, Usd.Relationship) and isinstance(spec, Sdf.RelationshipSpec):
        pass
    else:
        raise EditConflictError("Property kind changed since preview")
    if tuple(sorted(spec.ListInfoKeys())) != plan.authored_fields:
        raise EditConflictError("Authored property fields changed since preview")
    try:
        with Sdf.ChangeBlock():
            parent = layer.GetPrimAtPath(mapped_prim)
            if parent is None:
                raise EditConflictError("Property parent disappeared before deletion")
            parent.RemoveProperty(spec)
        if layer.GetPropertyAtPath(spec_path) is not None:
            raise EditConflictError("Property spec did not delete completely")
    except Exception:
        layer.ImportFromString(before)
        raise
    return EditUndo(layer.identifier, before, layer.ExportToString())
