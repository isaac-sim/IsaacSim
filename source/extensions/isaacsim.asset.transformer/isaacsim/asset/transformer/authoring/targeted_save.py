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

"""Revision-checked persistence for complete attributes and selected asset opinions.

Authored attribute specs move as one reviewed unit with safe metadata and
required applied API tokens. Unsupported path-bearing and list-op fields remain
visible with explicit reasons and never enter output images by accident.
"""

from __future__ import annotations

import hashlib
import os
import stat
import tempfile
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, replace
from graphlib import CycleError, TopologicalSorter
from pathlib import Path
from typing import Protocol
from urllib.parse import urlsplit

from isaacsim.asset.transformer.authoring.destination_discovery import (
    _declarations,
    _declared_mapping,
    _preferred_active_match,
    discover_destination_sites,
)
from isaacsim.asset.transformer.authoring.edit_transaction import (
    _context_digest,
    _ensure_layer_change_notice,
    _layer_context_token,
    _layer_digest_lock,
    _stage_layer_handles,
    _target_nodes,
)
from isaacsim.asset.transformer.authoring.inspection import _walk_layer_tree, _walk_nodes
from isaacsim.asset.transformer.authoring.routing import RouteDecision, route_prim, route_property, route_schema
from isaacsim.asset.transformer.authoring.structure import AssetStructureDetector, Eligibility, _resolve
from isaacsim.asset.transformer.models import RuleProfile
from pxr import Pcp, Sdf, Usd

__all__ = [
    "AuthoringBaseline",
    "AuthoredDelta",
    "SaveConflictError",
    "SavePlan",
    "SaveRecovery",
    "SaveResult",
    "PersistenceBackend",
    "LocalPersistenceBackend",
    "ValidatedSave",
    "collect_authored_deltas",
    "collect_authored_deltas_iter",
    "commit_targeted_save",
    "plan_targeted_save",
    "persist_live_layer_if_revision",
    "iter_targeted_save_plans",
    "retry_targeted_save",
    "validate_targeted_save",
    "advance_baseline_for_persisted_layers",
]


class SaveConflictError(RuntimeError):
    """A selected field, composition, permission, or storage revision changed."""


def _save_layers(
    stage: Usd.Stage, baseline: AuthoringBaseline | None = None, *, open_missing: bool = True
) -> dict[str, Sdf.Layer]:
    """Keep declared inactive destinations available for baseline and persistence.

    Args:
        stage: Live stage supplying active layers and asset declarations.
        baseline: Captured layer inventory, or None to discover declarations.
        open_missing: Open declared layers that are not loaded yet.

    Returns:
        Strong layer handles keyed by their USD identifiers.
    """
    layers = {layer.identifier: layer for layer in stage.GetUsedLayers()}
    if baseline is None:
        identifiers = {
            declaration.identifier
            for layer in tuple(layers.values())
            if layer.defaultPrim
            for declaration in _declarations(layer, open_missing=open_missing)
            if not declaration.missing
        }
    else:
        identifiers = dict(baseline.layer_text).keys()
    for identifier in identifiers:
        if identifier not in layers:
            layer = Sdf.Layer.FindOrOpen(identifier) if open_missing else Sdf.Layer.Find(identifier)
            if layer is not None:
                layers[identifier] = layer
    return layers


def _save_mapping(prim: Usd.Prim, layer: Sdf.Layer) -> tuple[Pcp.MapFunction, Sdf.Path]:
    """Return the unique active or declared mapping for a recommended save.

    Args:
        prim: Composed source occurrence.
        layer: Proposed destination layer.

    Returns:
        Namespace and time mapping, and the exact destination prim path.

    Raises:
        SaveConflictError: If no unique mapping can be proved.
    """
    matches = _target_nodes(prim, layer)
    if matches:
        node, path = _save_target(prim, layer)
        return Usd.EditTarget(layer, node).GetMapFunction(), path
    mapping = _declared_mapping(prim, layer)
    if mapping is None:
        raise SaveConflictError("Destination has no unique declared mapping")
    return mapping, mapping.MapTargetToSource(prim.GetPath())


def _digest(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


class PersistenceBackend(Protocol):
    """Byte-exact storage operations for local paths or opaque layer URLs."""

    def read_bytes(self, layer: Sdf.Layer) -> bytes:
        """Read the current durable image or raise if absent.

        Args:
            layer: Persisted USD layer.

        Returns:
            Exact current storage bytes.
        """
        ...

    def can_write(self, layer: Sdf.Layer) -> bool:
        """Check storage policy independently of Sdf edit/save permissions.

        Args:
            layer: Persisted USD layer.

        Returns:
            Whether the storage provider currently permits replacement.
        """
        ...

    def replace_if_revision(self, layer: Sdf.Layer, expected_digest: str, contents: bytes) -> None:
        """Recheck the expected revision immediately before durable replacement.

        This optimistic check is not an atomic compare-and-swap; a provider
        without conditional writes may race an external writer. The core reads
        back exact bytes before removing any source opinion.

        Args:
            layer: Persisted USD layer.
            expected_digest: SHA-256 of storage bytes authorized by validation.
            contents: Complete replacement image bytes.
        """
        ...


class LocalPersistenceBackend:
    """Filesystem persistence with an optional test-injected local writer.

    Args:
        writer: Optional local file writer for fault injection.
    """

    def __init__(self, writer: Callable[[Path, bytes], None] | None = None) -> None:
        self._writer = writer

    def read_bytes(self, layer: Sdf.Layer) -> bytes:
        """Read the named local persisted file.

        Args:
            layer: File-backed layer.

        Returns:
            Exact on-disk bytes.

        Raises:
            SaveConflictError: If the layer does not identify a persisted file.
        """
        path = Path(layer.realPath)
        if not path.is_file():
            raise SaveConflictError(f"Layer is not a persisted file: {layer.identifier}")
        return path.read_bytes()

    def can_write(self, layer: Sdf.Layer) -> bool:
        """Respect the mode bits of an existing local file.

        Args:
            layer: File-backed layer.

        Returns:
            Whether its mode permits replacement.
        """
        path = Path(layer.realPath)
        return path.is_file() and bool(stat.S_IMODE(path.stat().st_mode) & 0o222)

    def replace_if_revision(self, layer: Sdf.Layer, expected_digest: str, contents: bytes) -> None:
        """Recheck a local file then replace it via the selected writer.

        Args:
            layer: File-backed layer.
            expected_digest: SHA-256 of the reviewed file image.
            contents: Exact replacement bytes.

        Raises:
            PermissionError: If the layer file is read-only.
            SaveConflictError: If the persisted layer changed after review.
        """
        if not self.can_write(layer):
            raise PermissionError(f"Layer file is read-only: {layer.realPath}")
        if _digest(self.read_bytes(layer)) != expected_digest:
            raise SaveConflictError(f"On-disk layer changed during save: {layer.identifier}")
        writer = self._writer or _atomic_write
        writer(Path(layer.realPath), contents)


def _storage(backend: PersistenceBackend | None) -> PersistenceBackend:
    return backend if backend is not None else LocalPersistenceBackend()


def _disk_bytes(layer: Sdf.Layer, backend: PersistenceBackend) -> bytes:
    return backend.read_bytes(layer)


def _persisted_location(layer: Sdf.Layer) -> str:
    location = layer.realPath or (layer.identifier if "://" in layer.identifier else "")
    if not location:
        raise SaveConflictError(f"Layer has no persisted location: {layer.identifier}")
    return location


def _file_suffix(identifier: str | Path) -> str:
    return Path(urlsplit(str(identifier)).path).suffix.lower()


def _decode_layer_image(identifier: str, contents: bytes) -> str:
    """Decode a stored USD image without assuming its source is a local path.

    Args:
        identifier: Original layer URL or path, used only for its file extension.
        contents: Exact persisted USD bytes.

    Returns:
        USDA text representing the stored layer image.

    Raises:
        SaveConflictError: If the format is unsupported or the stored image cannot be decoded.
    """
    suffix = _file_suffix(identifier)
    if suffix not in {".usd", ".usda", ".usdc"}:
        raise SaveConflictError(f"Unsupported USD file format: {suffix}")
    descriptor, temporary = tempfile.mkstemp(suffix=suffix)
    snapshot = None
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(contents)
        snapshot = Sdf.Layer.OpenAsAnonymous(temporary)
        if snapshot is None:
            raise SaveConflictError(f"Could not decode stored USD layer: {identifier}")
        return snapshot.ExportToString()
    finally:
        # Crate layers retain a file mapping until the last layer handle is released.
        snapshot = None
        os.unlink(temporary)


def _layer_paths(layer: Sdf.Layer) -> tuple[str, ...]:
    paths: list[str] = []
    layer.Traverse(Sdf.Path.absoluteRootPath, lambda path: paths.append(str(path)))
    return tuple(paths)


def _list_op_text(value: object) -> str:
    parts = ("explicitItems", "prependedItems", "addedItems", "appendedItems", "deletedItems", "orderedItems")
    return repr(
        (bool(value.isExplicit), tuple((part, tuple(str(item) for item in getattr(value, part))) for part in parts))
    )


_LIST_OP_TYPES = tuple(
    getattr(Sdf, name)
    for name in (
        "Int64ListOp",
        "IntListOp",
        "PathListOp",
        "PayloadListOp",
        "ReferenceListOp",
        "StringListOp",
        "TokenListOp",
        "UInt64ListOp",
        "UIntListOp",
        "UnregisteredValueListOp",
    )
    if hasattr(Sdf, name)
)


def _fields_at_path(layer: Sdf.Layer, path: str, fallback_digest: list[str] | None = None) -> dict[str, str]:
    """Format one Sdf spec's authored fields without traversing its siblings.

    Args:
        layer: Layer containing the spec.
        path: Exact spec path.
        fallback_digest: Per-scan holder for an unsupported field's layer image digest.

    Returns:
        Authored field names mapped to stable comparison text.
    """
    spec = layer.GetObjectAtPath(path)
    if spec is None:
        return {}
    fields: dict[str, str] = {}
    fallback_digest = fallback_digest if fallback_digest is not None else []
    for key in spec.ListInfoKeys():
        try:
            value = spec.GetInfo(key)
            fields[key] = _list_op_text(value) if isinstance(value, _LIST_OP_TYPES) else repr(value)
        except (TypeError, RuntimeError):
            # Older USD does not convert this Sdf vector via GetInfo.
            if path == "/" and key == "subLayerOffsets":
                fields[key] = repr(tuple(layer.subLayerOffsets))
            else:
                if not fallback_digest:
                    fallback_digest.append(_digest(layer.ExportToString().encode()))
                fields[key] = f"<unavailable:{fallback_digest[0]}>"
    return fields


def _attribute_spec_text(layer: Sdf.Layer, path: str) -> str | None:
    """Snapshot all authored fields on one attribute as comparison text.

    Args:
        layer: Layer containing the exact attribute spec.
        path: Attribute spec path.

    Returns:
        Stable authored field map text, or None if the spec is absent.
    """
    return repr(tuple(sorted(_fields_at_path(layer, path).items()))) if layer.GetAttributeAtPath(path) else None


def _clone(text: str) -> Sdf.Layer:
    layer = Sdf.Layer.CreateAnonymous("authoring_snapshot.usda")
    if not layer.ImportFromString(text):
        raise SaveConflictError("Could not reconstruct a layer snapshot")
    return layer


def _layer_images_equal(left: str, right: str | None) -> bool:
    """Compare authored USD images without treating numeric spelling as an edit."""
    return left == right or (right is not None and _clone(left).ExportToString() == _clone(right).ExportToString())


@dataclass(frozen=True, slots=True)
class AuthoringBaseline:
    """Before-image of stage layers captured before interactive authoring begins."""

    layer_text: tuple[tuple[str, str], ...]
    disk_digests: tuple[tuple[str, str], ...]
    load_set: tuple[str, ...]
    muted_layers: tuple[str, ...]
    storage: PersistenceBackend | None = None
    verified_clean_tokens: tuple[tuple[str, tuple[str, str | int, int]], ...] = ()
    review_layer_text: tuple[tuple[str, str], ...] = ()

    @classmethod
    def capture_live(
        cls,
        stage: Usd.Stage,
        *,
        storage: PersistenceBackend | None = None,
        resolved_destinations: Iterable[Sdf.Layer] = (),
    ) -> AuthoringBaseline:
        """Prepare review from loaded layers without reading persisted files.

        Authored opinions in an already dirty edit layer are candidates for
        transfer. Its comparison image omits property opinions and API tokens;
        it is never used as a persisted before-image. Commit acquires those
        separately, only for files involved in the selected operations.

        Args:
            stage: Active context stage, including pending edits.
            storage: Backend retained for the eventual commit.
            resolved_destinations: Loaded layers explicitly resolved by save planning.

        Returns:
            In-memory review state with no storage revisions.

        Raises:
            ValueError: If ``stage`` is None.
        """
        if stage is None:
            raise ValueError("A stage is required")
        layers = _save_layers(stage, open_missing=False)
        layers.update((layer.identifier, layer) for layer in resolved_destinations)
        _ensure_layer_change_notice()
        with _layer_digest_lock:
            _stage_layer_handles[stage] = tuple(layers.values())
        texts = {identifier: layer.ExportToString() for identifier, layer in layers.items()}
        reviewed = tuple(sorted(texts.items()))
        source = stage.GetEditTarget().GetLayer()
        if source.dirty:
            comparison = _clone(texts[source.identifier])
            for path in sorted(_layer_paths(source), key=len, reverse=True):
                original = source.GetObjectAtPath(path)
                copied = comparison.GetObjectAtPath(path)
                if copied is None:
                    continue
                if isinstance(original, Sdf.PropertySpec):
                    comparison.GetPrimAtPath(copied.path.GetParentPath()).RemoveProperty(copied)
                elif isinstance(original, Sdf.PrimSpec):
                    if copied.HasInfo("apiSchemas"):
                        copied.ClearInfo("apiSchemas")
                    prim = stage.GetPrimAtPath(path)
                    if (
                        original.specifier == Sdf.SpecifierDef
                        and original.typeName
                        and prim
                        and not original.HasInfo("references")
                        and not original.HasInfo("payload")
                        and not any(spec.layer != source for spec in prim.GetPrimStack())
                    ):
                        if copied.nameParent is None:
                            del comparison.rootPrims[copied.name]
                        else:
                            del copied.nameParent.nameChildren[copied.name]
            texts[source.identifier] = comparison.ExportToString()
        return cls(
            tuple(sorted(texts.items())),
            (),
            tuple(sorted(str(path) for path in stage.GetLoadSet())),
            tuple(sorted(stage.GetMutedLayers())),
            _storage(storage),
            verified_clean_tokens=tuple(
                (layer.identifier, token)
                for layer in layers.values()
                if not layer.dirty and (token := _layer_context_token(layer))[0] == "clean"
            ),
            review_layer_text=reviewed,
        )

    @classmethod
    def capture(cls, stage: Usd.Stage, *, storage: PersistenceBackend | None = None) -> AuthoringBaseline:
        """Capture committed layer and composition state without changing the stage.

        Args:
            stage: Stage to inspect.
            storage: Injected storage backend for opaque layer URLs.

        Returns:
            Persisted before-images and composition state.

        Raises:
            ValueError: If ``stage`` is None.
        """
        if stage is None:
            raise ValueError("A stage is required")
        backend = _storage(storage)
        layers = sorted(_save_layers(stage).values(), key=lambda layer: layer.identifier)
        _ensure_layer_change_notice()
        with _layer_digest_lock:
            _stage_layer_handles[stage] = tuple(layers)
        persisted = tuple(
            (layer.identifier, backend.read_bytes(layer))
            for layer in layers
            if layer.realPath or "://" in layer.identifier
        )
        stored = dict(persisted)
        texts = tuple(
            (
                layer.identifier,
                (
                    _decode_layer_image(_persisted_location(layer), stored[layer.identifier])
                    if layer.identifier in stored
                    else layer.ExportToString()
                ),
            )
            for layer in layers
        )
        revisions = tuple((identifier, _digest(contents)) for identifier, contents in persisted)
        verified: list[tuple[str, tuple[str, str | int, int]]] = []
        baseline_text = dict(texts)
        for layer in layers:
            if layer.dirty:
                continue
            token = _layer_context_token(layer)
            if token[0] != "clean":
                continue
            if layer.ExportToString() == baseline_text[layer.identifier] and _layer_context_token(layer) == token:
                verified.append((layer.identifier, token))
        return cls(
            texts,
            revisions,
            tuple(sorted(str(path) for path in stage.GetLoadSet())),
            tuple(sorted(stage.GetMutedLayers())),
            backend,
            tuple(verified),
        )


@dataclass(frozen=True, slots=True)
class AuthoredDelta:
    """One authored field or complete attribute-spec change from the baseline."""

    id: str
    layer_identifier: str
    spec_path: str
    field: str
    before_text: str | None
    after_text: str | None
    status: str
    reason: str
    operation: str = ""
    primary_before_text: str | None = None
    primary_after_text: str | None = None


@dataclass(frozen=True, slots=True)
class SavePlan:
    """A reviewed candidate and its resolved destination, if supported."""

    delta: AuthoredDelta
    composed_prim_path: str
    property_name: str
    target_layer_identifier: str
    target_spec_path: str
    route: RouteDecision
    status: str
    reason: str
    profile_json: str = ""
    dependent_fields: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class ValidatedSave:
    """Immutable selected save images, checked again at commit time."""

    stage: Usd.Stage
    baseline: AuthoringBaseline
    selected: tuple[SavePlan, ...]
    live_text: tuple[tuple[str, str], ...]
    disk_digests: tuple[tuple[str, str], ...]
    output_text: tuple[tuple[str, str], ...]
    cleanup_text: tuple[tuple[str, str], ...]
    context_digest: str
    can_save: Callable[[Sdf.Layer], bool] | None
    storage: PersistenceBackend


@dataclass(frozen=True, slots=True)
class SaveRecovery:
    """Resume token when destination persisted but source cleanup did not."""

    validated: ValidatedSave
    persisted: tuple[str, ...]
    persisted_digests: tuple[tuple[str, str], ...]


@dataclass(frozen=True, slots=True)
class SaveResult:
    """Per-layer outcome and optional retry token."""

    persisted: tuple[str, ...]
    failed: tuple[str, ...]
    recovery: SaveRecovery | None
    checkpoint: AuthoringBaseline | None


def _carry_verified_clean_tokens(
    stage: Usd.Stage, baseline: AuthoringBaseline, updated_text: dict[str, str]
) -> tuple[tuple[str, tuple[str, str | int, int]], ...]:
    """Keep only previously verified layers unchanged by this checkpoint.

    Args:
        stage: Stage whose current layer revisions are checked.
        baseline: Prior before-image and verified clean tokens.
        updated_text: New checkpoint layer text by identifier.

    Returns:
        Still valid clean tokens; changed layers use the full diff next time.
    """
    old_text = dict(baseline.layer_text)
    prior = dict(baseline.verified_clean_tokens)
    kept = []
    for layer in stage.GetUsedLayers():
        identifier = layer.identifier
        token = prior.get(identifier)
        if (
            token is not None
            and not layer.dirty
            and old_text.get(identifier) == updated_text.get(identifier)
            and _layer_context_token(layer) == token
        ):
            kept.append((identifier, token))
    return tuple(sorted(kept))


def _implicit_over_scaffold(layer: Sdf.Layer, path: str, before: dict[str, str], after: dict[str, str]) -> bool:
    """Recognize an over that only holds child prims or property opinions.

    Args:
        layer: Current authored layer.
        path: New prim spec path.
        before: Baseline fields at this path.
        after: Current fields at this path.

    Returns:
        Whether the over is scaffolding whose children are reviewed independently.
    """
    if before or after != {"specifier": repr(Sdf.SpecifierOver)}:
        return False
    prim = layer.GetPrimAtPath(path)
    if prim is None:
        return False
    # Metadata-only declarations are also created by property inspectors. Their
    # parent overs must not become standalone changes when the fields are omitted.
    return bool(prim.properties or prim.nameChildren)


_ATTRIBUTE_DATA_FIELDS = frozenset({"default", "timeSamples", "connectionPaths", "spline"})
_PROPERTY_METADATA_FIELDS = {"customData", "documentation", "displayName", "displayGroup", "hidden"}
_PRIM_METADATA_FIELDS = {"customData", "assetInfo", "documentation", "displayName", "hidden", "kind"}


def _merge_dictionary(destination: dict, source: dict) -> dict:
    """Overlay USD dictionary metadata while retaining unrelated nested keys.

    Args:
        destination: Existing destination opinion.
        source: Stronger reviewed source opinion.

    Returns:
        Independent recursively merged dictionary.
    """
    result = dict(destination)
    for key, value in source.items():
        old = result.get(key)
        result[key] = _merge_dictionary(old, value) if isinstance(old, dict) and isinstance(value, dict) else value
    return result


def _overlaid_field_value(source: Sdf.Spec, destination: Sdf.Spec | None, field: str) -> object:
    """Apply one reviewed metadata field's shared destination overlay rule.

    Args:
        source: Authored source spec containing the field.
        destination: Existing destination spec, if any.
        field: Exact Sdf field key.

    Returns:
        Typed source value, recursively merged for USD dictionary metadata.
    """
    value = source.GetInfo(field)
    if field in {"customData", "assetInfo"} and isinstance(value, dict) and destination is not None:
        if destination.HasInfo(field):
            existing = destination.GetInfo(field)
            if isinstance(existing, dict):
                return _merge_dictionary(existing, value)
    return value


def _dictionary_removes_key(before: dict, after: dict) -> bool:
    """Detect key deletion that copying a merged metadata field cannot express.

    Args:
        before: Persisted source dictionary before editing.
        after: Current source dictionary.

    Returns:
        Whether a nested key was removed without replacing its parent value.
    """
    for key, old in before.items():
        if key not in after:
            return True
        new = after[key]
        if isinstance(old, dict) and isinstance(new, dict) and _dictionary_removes_key(old, new):
            return True
    return False


def _field_value_is_portable(value: object) -> bool:
    """Reject authored values whose paths would change meaning across layers.

    Args:
        value: One USD field value or nested metadata element.

    Returns:
        Whether the value has no embedded asset or scene path.
    """
    if isinstance(value, (Sdf.Path, Sdf.AssetPath)):
        return False
    if isinstance(value, dict):
        return all(_field_value_is_portable(key) and _field_value_is_portable(item) for key, item in value.items())
    if isinstance(value, (list, tuple)):
        return all(_field_value_is_portable(item) for item in value)
    type_name = type(value).__name__
    return "AssetPath" not in type_name and "PathArray" not in type_name


def _supported_field_reason(field: str, spec: object, property_path: bool, value: object) -> tuple[bool, str]:
    """Classify one changed field without treating composition as a field save.

    Args:
        field: Authored Sdf field key.
        spec: Current property or prim spec.
        property_path: Whether the spec is a property.
        value: Current authored field value.

    Returns:
        Candidate status and concise reason.
    """
    if field == "default" and isinstance(spec, Sdf.AttributeSpec):
        if str(spec.typeName).lower().startswith("asset") or not _field_value_is_portable(value):
            return False, "Asset or scene paths need relocation before saving in another layer"
        return True, "Exact attribute default or value block"
    if field == "timeSamples" and isinstance(spec, Sdf.AttributeSpec):
        if str(spec.typeName).lower().startswith("asset") or not _field_value_is_portable(value):
            return False, "Time samples contain asset or scene paths needing relocation"
        return True, "Exact attribute time-sample map"
    if field == "targetPaths" and isinstance(spec, Sdf.RelationshipSpec):
        return True, "Relationship list-op replacement"
    metadata_fields = _PROPERTY_METADATA_FIELDS if property_path else _PRIM_METADATA_FIELDS
    if field in metadata_fields and _field_value_is_portable(value):
        return True, "Exact path-free metadata field"
    if field in metadata_fields:
        return False, "Metadata contains asset or scene paths needing relocation"
    if field == "connectionPaths":
        return False, "Connection paths need a mapped list-op merge"
    if field == "apiSchemas":
        return False, "Applied API list-op needs dependency-aware merge"
    if field in {"typeName", "custom", "variability", "specifier"}:
        return False, "Standalone spec scaffolding needs a whole-spec review"
    if value is None:
        return False, "Erasing a local field needs a deletion review"
    return False, f"Field {field} has no safe targeted Save adapter"


def _attribute_spec_reason(before: Sdf.AttributeSpec | None, after: Sdf.AttributeSpec | None) -> str:
    """Reject an attribute unit if any authored field cannot move safely.

    Args:
        before: Persisted source attribute, if present.
        after: Current authored source attribute, if present.

    Returns:
        Empty string when the entire authored spec is portable, otherwise a reason.
    """
    if after is None:
        return "Deleting an attribute spec needs explicit destination review"
    if before is not None:
        removed_data = _ATTRIBUTE_DATA_FIELDS.intersection(before.ListInfoKeys()) - set(after.ListInfoKeys())
        if removed_data:
            return f"Removing authored attribute {sorted(removed_data)[0]} needs explicit deletion review"
    for field in after.ListInfoKeys():
        if field == "connectionPaths":
            return "Attribute connectionPaths need a mapped list-op adapter"
        if field == "spline":
            return "Attribute spline data needs a dedicated adapter"
        if field in {"default", "timeSamples"} and str(after.typeName).lower().startswith("asset"):
            return "Asset values need relocation before saving in another layer"
        value = after.GetInfo(field)
        if isinstance(value, _LIST_OP_TYPES):
            return f"Attribute field {field} needs a list-op adapter"
        if not _field_value_is_portable(value):
            return f"Attribute field {field} contains asset or scene paths needing relocation"
        if field in {"customData", "assetInfo"} and before is not None and before.HasInfo(field):
            old = before.GetInfo(field)
            if isinstance(old, dict) and isinstance(value, dict) and _dictionary_removes_key(old, value):
                return "Dictionary key deletion needs explicit destination review"
    return ""


def _anonymous_layer_matches_baseline(layer: Sdf.Layer, text: str) -> bool:
    """Prove an unverified anonymous layer still has its captured image.

    Anonymous Kit session layers can already be dirty when the baseline is
    captured, so they have no verified-clean token. Check their exact authored
    content once per collection instead of treating that unchanged layer as a
    composition conflict. Dirty tokens include a content digest; clean tokens
    are paired with an exact export comparison.

    Args:
        layer: Unverified anonymous stage layer.
        text: Baseline authored image.

    Returns:
        Whether the layer still equals its captured image at a stable revision.
    """
    if not layer.anonymous:
        return False
    token = _layer_context_token(layer)
    matches = token[1] == _digest(text.encode()) if token[0] == "dirty" else layer.ExportToString() == text
    return matches and _layer_context_token(layer) == token


_VALUE_TOPOLOGY_FIELDS = frozenset(
    {
        "active",
        "apiSchemas",
        "inherits",
        "instanceable",
        "payload",
        "references",
        "specializes",
        "specifier",
        "typeName",
        "variantChildren",
        "variantSelections",
        "variantSetNames",
    }
)


def _source_topology_unchanged(before: Sdf.Layer, after: Sdf.Layer) -> bool:
    """Check composition inputs while permitting edits to property specs.

    Args:
        before: Persisted source layer.
        after: Live source layer.

    Returns:
        Whether the source layer still describes the same prim composition.
    """
    if (
        tuple(before.subLayerPaths) != tuple(after.subLayerPaths)
        or tuple(before.subLayerOffsets) != tuple(after.subLayerOffsets)
        or before.defaultPrim != after.defaultPrim
    ):
        return False
    before_paths = {path for path in _layer_paths(before) if Sdf.Path(path).IsPrimPath()}
    after_paths = {path for path in _layer_paths(after) if Sdf.Path(path).IsPrimPath()}
    if not before_paths.issubset(after_paths):
        return False
    for path in after_paths - before_paths:
        spec = after.GetPrimAtPath(path)
        if spec.specifier != Sdf.SpecifierOver or set(spec.ListInfoKeys()) - {
            "specifier",
            "primChildren",
            "propertyChildren",
        }:
            return False
    for path in before_paths:
        old_spec = before.GetPrimAtPath(path)
        new_spec = after.GetPrimAtPath(path)
        for field in _VALUE_TOPOLOGY_FIELDS:
            old = old_spec.GetInfo(field) if old_spec.HasInfo(field) else None
            new = new_spec.GetInfo(field) if new_spec.HasInfo(field) else None
            if old != new:
                return False
    return True


def _same_typed_value(left: object, right: object) -> bool:
    """Compare two USD values without lossy string rendering.

    Args:
        left: Newly authored value.
        right: Persisted prior effective value.

    Returns:
        Whether exact USD value type and contents match.
    """
    if type(left) is not type(right) or isinstance(left, Sdf.ValueBlock):
        return False
    try:
        return bool(left == right)
    except (TypeError, ValueError):
        return False


def _new_default_is_semantic_noop(
    stage: Usd.Stage,
    layer: Sdf.Layer,
    path: str,
    baseline_layer: Sdf.Layer,
    clean_layers: dict[str, Sdf.Layer],
    occurrence_counts: dict[tuple[str, str], int],
) -> bool:
    """Prove that a new default equals the pre-edit composed default.

    Args:
        stage: Current stage with unchanged composition topology.
        layer: Edited source layer.
        path: Exact source attribute spec path.
        baseline_layer: Persisted source layer before editing.
        clean_layers: Other layers proved equal to persisted before-images.
        occurrence_counts: Cached source prim occurrence counts.

    Returns:
        Whether the new default adds no effective value change.
    """
    source = layer.GetAttributeAtPath(path)
    old = baseline_layer.GetAttributeAtPath(path)
    if source is None or not source.HasInfo("default") or (old is not None and old.HasInfo("default")):
        return False
    if any(
        source.HasInfo(field) or (old is not None and old.HasInfo(field))
        for field in ("timeSamples", "connectionPaths", "spline")
    ):
        return False
    authored = source.GetInfo("default")
    if isinstance(authored, Sdf.ValueBlock) or not _field_value_is_portable(authored):
        return False
    prim_path = str(Sdf.Path(path).GetPrimPath())
    if occurrence_counts.get((layer.identifier, prim_path)) != 1:
        return False
    # A remapped source path can have a different effective baseline in each
    # occurrence. Restrict this optimization to the exact composed path.
    prim = stage.GetPrimAtPath(prim_path)
    if not prim:
        return False
    attribute = prim.GetAttribute(Sdf.Path(path).name)
    if not attribute:
        return False
    stack = list(attribute.GetPropertyStack())
    matches = [
        index
        for index, spec in enumerate(stack)
        if spec.layer.identifier == layer.identifier and str(spec.path) == path
    ]
    if len(matches) != 1:
        return False
    if any(spec.HasInfo("default") or spec.HasInfo("timeSamples") for spec in stack[: matches[0]]):
        return False
    for spec in stack[matches[0] + 1 :]:
        persisted = (
            baseline_layer if spec.layer.identifier == layer.identifier else clean_layers.get(spec.layer.identifier)
        )
        if persisted is None:
            return False
        prior_spec = persisted.GetAttributeAtPath(spec.path)
        if prior_spec is None:
            return False
        if prior_spec.HasInfo("timeSamples"):
            return False
        if prior_spec.HasInfo("default"):
            return _same_typed_value(authored, prior_spec.GetInfo("default"))
    fallback = prim.GetPrimDefinition().GetAttributeFallbackValue(attribute.GetName())
    return fallback is not None and _same_typed_value(authored, fallback)


def collect_authored_deltas_iter(stage: Usd.Stage, baseline: AuthoringBaseline) -> Iterator[tuple[AuthoredDelta, ...]]:
    """Yield exact delta batches after bounded groups of spec paths.

    A layer is skipped only if capture proved its live authored image equal to
    the stored baseline and its clean wrapper/revision token remains unchanged.
    Every other layer uses the complete field comparison, including unsupported
    fields and composition changes. Attribute declarations and metadata alone do
    not create Review Save rows; when authored data changes, its full current
    attribute spec, including metadata, remains one atomic review unit.
    A newly copied default is omitted only when a stable composition stack proves
    that it equals the persisted effective default or schema fallback. Ambiguous
    occurrences, animation, blocks, and existing source defaults stay reviewable.

    Args:
        stage: Current stage.
        baseline: Persisted before-images and optional verified clean tokens.

    Yields:
        Field-level authored deltas for at most 64 spec paths, possibly empty.
    """
    originals = dict(baseline.layer_text)
    review_images = dict(baseline.review_layer_text)
    reviewed_sources: dict[str, Sdf.Layer] = {}
    verified = dict(baseline.verified_clean_tokens)
    composition_fields = {
        "subLayers",
        "subLayerOffsets",
        "references",
        "payload",
        "variantSelections",
        "variantSetNames",
        "variantChildren",
        "primChildren",
        "propertyChildren",
        "defaultPrim",
    }
    used_layers = tuple(stage.GetUsedLayers())
    clean_layers: dict[str, Sdf.Layer] = {}
    for candidate in used_layers:
        token = verified.get(candidate.identifier)
        if token is not None and not candidate.dirty and _layer_context_token(candidate) == token:
            clean_layers[candidate.identifier] = candidate
    composition_context_unchanged = (
        {candidate.identifier for candidate in used_layers}.issubset(originals)
        and tuple(sorted(str(path) for path in stage.GetLoadSet())) == baseline.load_set
        and tuple(sorted(stage.GetMutedLayers())) == baseline.muted_layers
    )
    occurrence_counts: dict[tuple[str, str], int] | None = None
    anonymous_unchanged: dict[str, bool] = {}
    for layer in used_layers:
        identifier = layer.identifier
        if identifier not in originals:
            continue
        expected_token = verified.get(identifier)
        if expected_token is not None and not layer.dirty and _layer_context_token(layer) == expected_token:
            if _layer_context_token(layer) == expected_token:
                yield ()
                continue
        before_layer = _clone(originals[identifier])
        paths = sorted(set(_layer_paths(before_layer)) | set(_layer_paths(layer)))
        found: list[AuthoredDelta] = []
        composition_changed = False
        semantic_context_safe: bool | None = None
        before_fallback_digest: list[str] = []
        after_fallback_digest: list[str] = []
        for index, path in enumerate(paths):
            before = _fields_at_path(before_layer, path, before_fallback_digest)
            after = _fields_at_path(layer, path, after_fallback_digest)
            if _implicit_over_scaffold(layer, path, before, after):
                continue
            property_path = Sdf.Path(path).IsPropertyPath()
            spec = layer.GetAttributeAtPath(path) if property_path else None
            relationship = layer.GetRelationshipAtPath(path) if property_path else None
            before_attribute = before_layer.GetAttributeAtPath(path) if property_path else None
            if spec is not None or before_attribute is not None:
                # Attribute metadata and declarations travel with a real data edit,
                # but do not create standalone Review Save rows.
                data_changed = any(before.get(field) != after.get(field) for field in _ATTRIBUTE_DATA_FIELDS)
                if (
                    data_changed
                    and spec is not None
                    and before.get("default") is None
                    and after.get("default") is not None
                ):
                    only_default_data_changed = all(
                        before.get(field) == after.get(field) for field in _ATTRIBUTE_DATA_FIELDS - {"default"}
                    )
                    if only_default_data_changed and composition_context_unchanged:
                        if semantic_context_safe is None:
                            semantic_context_safe = _source_topology_unchanged(before_layer, layer)
                            if semantic_context_safe:
                                for other in used_layers:
                                    if other.identifier == identifier or other.identifier in clean_layers:
                                        continue
                                    if other.identifier not in anonymous_unchanged:
                                        anonymous_unchanged[other.identifier] = _anonymous_layer_matches_baseline(
                                            other, originals[other.identifier]
                                        )
                                    if not anonymous_unchanged[other.identifier]:
                                        semantic_context_safe = False
                                        break
                        if semantic_context_safe:
                            if occurrence_counts is None:
                                occurrence_counts = {}
                                for prim_index, composed_prim in enumerate(stage.TraverseAll()):
                                    for prim_spec in composed_prim.GetPrimStack():
                                        key = (prim_spec.layer.identifier, str(prim_spec.path))
                                        occurrence_counts[key] = occurrence_counts.get(key, 0) + 1
                                    if (prim_index + 1) % 64 == 0:
                                        yield ()
                            if _new_default_is_semantic_noop(
                                stage, layer, path, before_layer, clean_layers, occurrence_counts
                            ):
                                data_changed = False
                if data_changed:
                    reason = _attribute_spec_reason(before_attribute, spec)
                    found.append(
                        AuthoredDelta(
                            f"{identifier}|{path}|attributeSpec",
                            identifier,
                            path,
                            "attributeSpec",
                            repr(tuple(sorted(before.items()))) if before_attribute else None,
                            repr(tuple(sorted(after.items()))) if spec else None,
                            "unsupported" if reason else "candidate",
                            reason or "Complete authored attribute spec",
                            "spec",
                            before.get("default"),
                            after.get("default"),
                        )
                    )
                if (index + 1) % 64 == 0:
                    yield tuple(found)
                    found = []
                continue
            new_attribute_with_value = (
                not before
                and spec is not None
                and ("default" in after or "timeSamples" in after)
                and not spec.connectionPathList.GetAddedOrExplicitItems()
            )
            new_relationship_with_targets = not before and relationship is not None and "targetPaths" in after
            new_definition = (
                not property_path
                and not before
                and after.get("typeName")
                and layer.GetPrimAtPath(path).specifier == Sdf.SpecifierDef
            )
            if new_definition:
                found.append(
                    AuthoredDelta(
                        f"{identifier}|{path}|primDefinition",
                        identifier,
                        path,
                        "primDefinition",
                        None,
                        after["typeName"],
                        "candidate",
                        "New typed prim definition",
                        "author",
                    )
                )
            initial_fields: set[str] = set()
            if not property_path and identifier in review_images:
                if identifier not in reviewed_sources:
                    reviewed_sources[identifier] = _clone(review_images[identifier])
                initial_prim = reviewed_sources[identifier].GetPrimAtPath(path)
                if initial_prim is not None and initial_prim.HasInfo("apiSchemas"):
                    initial_fields.add("apiSchemas")
            for field in sorted(before.keys() | after.keys() | initial_fields):
                if new_definition and field in {"typeName", "specifier"}:
                    continue
                if field in composition_fields:
                    composition_changed |= before.get(field) != after.get(field)
                    continue
                old = before.get(field)
                new = after.get(field)
                initial_tokens: set[str] = set()
                if field == "apiSchemas" and identifier in review_images:
                    if identifier not in reviewed_sources:
                        reviewed_sources[identifier] = _clone(review_images[identifier])
                    initial_spec = reviewed_sources[identifier].GetPrimAtPath(path)
                    if initial_spec is not None and initial_spec.HasInfo(field):
                        initial_tokens = set(initial_spec.GetInfo(field).GetAddedOrExplicitItems())
                current_tokens_for_delete = set()
                if field == "apiSchemas" and layer.GetPrimAtPath(path) is not None:
                    current_op_for_delete = layer.GetPrimAtPath(path).GetInfo(field)
                    if current_op_for_delete is not None:
                        current_tokens_for_delete = set(current_op_for_delete.GetAddedOrExplicitItems())
                if old == new and not (initial_tokens - current_tokens_for_delete):
                    continue
                if (new_attribute_with_value and field in {"typeName", "variability", "custom"}) or (
                    new_relationship_with_targets and field in {"variability", "custom"}
                ):
                    # These authored fields are required to materialize the newly
                    # created property spec; _set_default/_set_relationship copy
                    # them together with its one actionable value opinion.
                    continue
                current_spec = (
                    spec
                    if property_path and spec is not None
                    else relationship if property_path else layer.GetPrimAtPath(path)
                )
                if field == "apiSchemas" and current_spec is not None:
                    current_op = current_spec.GetInfo(field) or Sdf.TokenListOp()
                    previous_spec = before_layer.GetPrimAtPath(path)
                    previous_op = previous_spec.GetInfo(field) if previous_spec is not None else Sdf.TokenListOp()
                    previous_tokens = set(previous_op.GetAddedOrExplicitItems())
                    current_tokens = set(current_op.GetAddedOrExplicitItems())
                    deleted_tokens = (previous_tokens | initial_tokens) - current_tokens
                    deleted_tokens.update(set(current_op.deletedItems) - set(previous_op.deletedItems))
                    token_changes_found = False
                    if deleted_tokens:
                        for token in sorted(deleted_tokens):
                            found.append(
                                AuthoredDelta(
                                    f"{identifier}|{path}|apiSchemas|delete:{token}",
                                    identifier,
                                    path,
                                    field,
                                    old,
                                    new,
                                    "candidate",
                                    "Removed applied API",
                                    f"delete:{token}",
                                )
                            )
                        token_changes_found = True
                    added_tokens = current_tokens - previous_tokens
                    if added_tokens:
                        for token in sorted(added_tokens):
                            found.append(
                                AuthoredDelta(
                                    f"{identifier}|{path}|apiSchemas|{token}",
                                    identifier,
                                    path,
                                    field,
                                    old,
                                    new,
                                    "candidate",
                                    "Added applied API",
                                    f"apply:{token}",
                                )
                            )
                        token_changes_found = True
                    if token_changes_found or (
                        previous_tokens.issubset(current_tokens) and not current_op.deletedItems
                    ):
                        continue
                supported, reason = _supported_field_reason(
                    field,
                    current_spec,
                    property_path,
                    current_spec.GetInfo(field) if current_spec is not None and new is not None else None,
                )
                if supported and field in {"customData", "assetInfo"}:
                    before_spec = before_layer.GetObjectAtPath(path)
                    if before_spec is not None and before_spec.HasInfo(field):
                        prior = before_spec.GetInfo(field)
                        current = current_spec.GetInfo(field)
                        if (
                            isinstance(prior, dict)
                            and isinstance(current, dict)
                            and _dictionary_removes_key(prior, current)
                        ):
                            supported, reason = False, "Dictionary key deletion needs explicit destination review"
                supported = supported and new is not None
                if new is None:
                    reason = "Erasing a local field needs a deletion review"
                operation = "erase_local" if new is None else ("author" if old is None else "replace")
                if field == "default" and spec is not None and isinstance(spec.default, Sdf.ValueBlock):
                    operation = "block"
                found.append(
                    AuthoredDelta(
                        f"{identifier}|{path}|{field}",
                        identifier,
                        path,
                        field,
                        old,
                        new,
                        "candidate" if supported else "unsupported",
                        reason,
                        operation,
                    )
                )
            if (index + 1) % 64 == 0:
                yield tuple(found)
                found = []
        if composition_changed:
            found.append(
                AuthoredDelta(
                    f"{identifier}|composition",
                    identifier,
                    "/",
                    "composition",
                    None,
                    None,
                    "scope",
                    "Composition edits require a separate stage save review",
                    "composition",
                )
            )
        yield tuple(found)


def collect_authored_deltas(stage: Usd.Stage, baseline: AuthoringBaseline) -> tuple[AuthoredDelta, ...]:
    """Report reviewable data and prim fields, including unsupported edits.

    Attribute-only metadata or declaration changes are omitted until a default,
    sample map, connection list, or spline changes on the same authored spec.

    Args:
        stage: Current stage.
        baseline: Persisted before-images captured at attachment.

    Returns:
        Field-level authored deltas in stable layer and path order.
    """
    return tuple(delta for batch in collect_authored_deltas_iter(stage, baseline) for delta in batch)


def _occurrence_index(
    stage: Usd.Stage, deltas: tuple[AuthoredDelta, ...]
) -> dict[tuple[str, str], tuple[tuple[str, str], ...]]:
    """Map requested authored sites to all composed property occurrences once.

    The property-name filter avoids querying stacks for unrelated geometry
    properties. Multiple occurrences remain explicit so callers can reject an
    ambiguous source exactly as the per-delta scan did.

    Args:
        stage: Stage with the current composition.
        deltas: Ordered authored changes to inspect in this planning pass.

    Returns:
        Source layer/spec keys mapped to sorted composed prim/property sites.
    """
    requested = {(delta.layer_identifier, delta.spec_path) for delta in deltas if delta.status == "candidate"}
    if not requested:
        return {}
    names = {Sdf.Path(spec_path).name for _layer, spec_path in requested if Sdf.Path(spec_path).IsPropertyPath()}
    prim_sites = {key for key in requested if not Sdf.Path(key[1]).IsPropertyPath()}
    hits: dict[tuple[str, str], set[tuple[str, str]]] = {key: set() for key in requested}
    for prim in stage.TraverseAll():
        prim_path = str(prim.GetPath())
        if prim_sites:
            for spec in prim.GetPrimStack():
                key = (spec.layer.identifier, str(spec.path))
                if key in prim_sites:
                    hits[key].add((prim_path, ""))
        for prop in prim.GetProperties():
            name = prop.GetName()
            if name not in names:
                continue
            for spec in prop.GetPropertyStack():
                key = (spec.layer.identifier, str(spec.path))
                if key in hits:
                    hits[key].add((prim_path, name))
    return {key: tuple(sorted(occurrences)) for key, occurrences in hits.items()}


def _source_path(structure: object, composed_path: str) -> str:
    return structure.source_default_prim_path + composed_path[len(structure.composed_root_path) :]


def _source_is_allowed(stage: Usd.Stage, source_identifier: str, structure: object) -> bool:
    return source_identifier in {structure.source_layer_identifier, stage.GetRootLayer().identifier}


def _target_layer(stage: Usd.Stage, destination: str, source_identifier: str) -> Sdf.Layer | None:
    root = Sdf.Layer.Find(source_identifier)
    if root is None:
        return None
    return _resolve(root, destination)


def _base_route(stage: Usd.Stage, structure: object, profile: RuleProfile) -> RouteDecision:
    """Resolve the enabled profile base asset against the detected composition.

    Args:
        stage: Stage containing the asset composition.
        structure: Detected asset structure for the edited prim.
        profile: Profile whose interface rule may name the base asset.

    Returns:
        Base route or an explicit mismatch/unavailable diagnostic.
    """
    configured = {
        rule.params.get("base_layer")
        for rule in profile.rules
        if rule.enabled
        and rule.type.rsplit(".", 1)[-1] == "InterfaceConnectionRule"
        and isinstance(rule.params.get("base_layer"), str)
        and rule.params.get("base_layer")
    }
    if len(configured) > 1:
        return RouteDecision("unsupported", "", "", "", "", "Profile declares conflicting base layers")
    if configured:
        path = next(iter(configured))
        layer = _target_layer(stage, path, structure.source_layer_identifier)
        if layer is None:
            return RouteDecision("unsupported", "", "", "", "", f"Profile base layer is unavailable: {path}")
        if layer.identifier != structure.base_layer_identifier:
            return RouteDecision("unsupported", "", "", "", "", "Profile base layer differs from asset base")
    return RouteDecision(
        "base", structure.base_layer_identifier, "", "", "", "No usable field route matched; use the base layer"
    )


def _origin_route(
    prim: Usd.Prim,
    name: str,
    delta: AuthoredDelta,
    baseline_text: dict[str, str],
    baseline_layers: dict[str, Sdf.Layer | None],
) -> RouteDecision | None:
    """Find one pre-edit authored-data supplier for an unmatched property.

    Args:
        prim: Composed prim whose property stack orders opinions by strength.
        name: Changed property name.
        delta: Current authored attribute change.
        baseline_text: Persisted layer before-images.
        baseline_layers: Per-planning-pass parsed before-image cache.

    Returns:
        Original-layer route, explicit ambiguity, or None for a new property.
    """
    if delta.field not in {"attributeSpec", "default", "timeSamples"}:
        return None
    source = Sdf.Layer.Find(delta.layer_identifier)
    source_attr = source.GetAttributeAtPath(delta.spec_path) if source is not None else None
    prop = prim.GetAttribute(name)
    if source_attr is None or not prop:
        return None
    fields = {"default", "timeSamples"} if delta.field == "attributeSpec" else {delta.field}
    fields = {field for field in fields if source_attr.HasInfo(field)}
    if not fields:
        return None
    suppliers: set[str] = set()
    for field in fields:
        supplier = None
        for spec in prop.GetPropertyStack():
            identifier = spec.layer.identifier
            if identifier not in baseline_text:
                return RouteDecision(
                    "unsupported", "", "", "", "", "Original opinion layer was not captured at baseline"
                )
            if identifier not in baseline_layers:
                try:
                    baseline_layers[identifier] = _clone(baseline_text[identifier])
                except SaveConflictError:
                    return RouteDecision("unsupported", "", "", "", "", "Original opinion baseline cannot be parsed")
            before_layer = baseline_layers[identifier]
            if before_layer is None:
                return RouteDecision("unsupported", "", "", "", "", "Original opinion baseline is unavailable")
            before = before_layer.GetAttributeAtPath(spec.path) if before_layer is not None else None
            if before is not None and before.HasInfo(field):
                try:
                    _save_target(prim, spec.layer, str(spec.path.GetPrimPath()))
                except SaveConflictError:
                    return RouteDecision("unsupported", "", "", "", "", "Original opinion has no unique active mapping")
                supplier = identifier
                break
        if supplier is not None:
            suppliers.add(supplier)
    if len(suppliers) > 1:
        return RouteDecision("unsupported", "", "", "", "", "Data fields have different original layers")
    if not suppliers:
        return None
    return RouteDecision(
        "origin", next(iter(suppliers)), "", "", "", "No profile field rule matched; keep the original opinion layer"
    )


def _route_delta(
    stage: Usd.Stage,
    structure: object,
    profile: RuleProfile,
    prim: Usd.Prim,
    name: str,
    delta: AuthoredDelta,
    baseline_text: dict[str, str],
    baseline_layers: dict[str, Sdf.Layer | None],
) -> RouteDecision:
    """Route ordinary values by property rule and formerly deferred fields to base.

    Args:
        stage: Current composed stage.
        structure: Detected asset structure.
        profile: Reviewed Transformer rules.
        prim: Composed prim containing the changed field.
        name: Property name, or empty for prim metadata.
        delta: Exact field change being routed.
        baseline_text: Persisted layer before-images.
        baseline_layers: Per-pass parsed before-image cache.

    Returns:
        Property route, resolved profile base, or an explicit diagnostic.
    """
    source_layer = Sdf.Layer.Find(delta.layer_identifier)
    source_attr = source_layer.GetAttributeAtPath(delta.spec_path) if source_layer is not None else None
    was_deferred = (
        delta.field not in {"default", "targetPaths", "attributeSpec"}
        or delta.operation == "block"
        or delta.field == "default"
        and source_attr is not None
        and source_attr.GetNumTimeSamples() > 0
    )
    if delta.field == "apiSchemas" and delta.operation.startswith(("apply:", "delete:")):
        route = route_schema(
            profile,
            prim,
            delta.operation.split(":", 1)[1],
            source_prim_path=_source_path(structure, str(prim.GetPath())),
        )
        if route.status == "unmatched" and delta.operation.startswith("delete:"):
            return RouteDecision(
                "origin", delta.layer_identifier, "", "", "", "Delete on the layer that authored the API"
            )
        return route
    if not name:
        route = route_prim(profile, prim, source_prim_path=_source_path(structure, str(prim.GetPath())))
        if route.status != "unmatched":
            return route
        return _base_route(stage, structure, profile)
    route = (
        RouteDecision("unmatched", "", "", "", "", "No field route")
        if was_deferred
        else route_property(profile, prim, name, source_prim_path=_source_path(structure, str(prim.GetPath())))
    )
    if route.status != "unmatched":
        return route
    origin = _origin_route(prim, name, delta, baseline_text, baseline_layers)
    return origin or _base_route(stage, structure, profile)


def _attribute_data_matches_baseline(current: Sdf.AttributeSpec | None, baseline: Sdf.AttributeSpec | None) -> bool:
    """Prove the live destination's data matches its persisted before-image.

    Args:
        current: Live destination attribute, if present.
        baseline: Persisted destination attribute, if present.

    Returns:
        Whether type and every authored data field are unchanged.
    """
    if current is None or baseline is None:
        return current is baseline
    if current.typeName != baseline.typeName:
        return False
    for field in _ATTRIBUTE_DATA_FIELDS:
        if current.HasInfo(field) != baseline.HasInfo(field):
            return False
        if not current.HasInfo(field):
            continue
        try:
            live = current.GetInfo(field)
            prior = baseline.GetInfo(field)
            if type(live) is not type(prior):
                return False
            if isinstance(live, _LIST_OP_TYPES):
                if _list_op_text(live) != _list_op_text(prior):
                    return False
            elif not bool(live == prior):
                return False
        except (TypeError, ValueError, RuntimeError):
            return False
    return True


def _destination_attribute_data_changed(
    source_layer: Sdf.Layer | None,
    source_path: str,
    destination_layer: Sdf.Layer | None,
    destination_path: str,
    baseline_destination_layer: Sdf.Layer | None,
) -> bool | None:
    """Compare the reviewed data overlay against stable destination data.

    A same-layer Save persists its dirty source. A cross-layer field is omitted
    only when the current destination still matches its persisted before-image
    and the source writes no different authored default or samples. Metadata
    does not make a destination value change; unsupported path kinds fail closed.

    Args:
        source_layer: Current source layer containing the attribute.
        source_path: Exact source attribute spec path.
        destination_layer: Current destination layer.
        destination_path: Exact mapped destination attribute spec path.
        baseline_destination_layer: Persisted destination before-image.

    Returns:
        True if destination data changes, False if provably unchanged, or None
        if indeterminate or same-layer persistence is required.
    """
    if (
        source_layer is None
        or destination_layer is None
        or baseline_destination_layer is None
        or not source_path
        or not destination_path
    ):
        return None
    if source_layer.identifier == destination_layer.identifier and source_path == destination_path:
        return None
    source = source_layer.GetAttributeAtPath(source_path)
    if source is None or any(source.HasInfo(field) for field in ("connectionPaths", "spline")):
        return None
    destination = destination_layer.GetAttributeAtPath(destination_path)
    persisted = baseline_destination_layer.GetAttributeAtPath(destination_path)
    if not _attribute_data_matches_baseline(destination, persisted):
        return None
    if destination is not None and source.typeName != destination.typeName:
        return None
    for field in ("default", "timeSamples"):
        if not source.HasInfo(field):
            continue
        if destination is None or not destination.HasInfo(field):
            return True
        authored = source.GetInfo(field)
        existing = destination.GetInfo(field)
        if type(authored) is not type(existing):
            return True
        try:
            if not bool(authored == existing):
                return True
        except (TypeError, ValueError):
            return None
    return False


def plan_targeted_save(
    stage: Usd.Stage,
    baseline: AuthoringBaseline,
    deltas: Iterable[AuthoredDelta],
    profile: RuleProfile,
    *,
    on_omitted: Callable[[AuthoredDelta, str], None] | None = None,
) -> tuple[SavePlan, ...]:
    """Resolve authored changes to reviewed destinations in one planning pass.

    Args:
        stage: Current composed stage.
        baseline: Persisted before-images.
        deltas: Authored fields to classify.
        profile: Ordered batch routing profile.
        on_omitted: Optional callback for proven destination-data no-ops;
            receives the omitted delta and ``destination_data_unchanged``.

    Returns:
        Reviewed route candidates with explicit unresolved reasons.
    """
    return tuple(iter_targeted_save_plans(stage, baseline, deltas, profile, on_omitted=on_omitted))


def iter_targeted_save_plans(
    stage: Usd.Stage,
    baseline: AuthoringBaseline,
    deltas: Iterable[AuthoredDelta],
    profile: RuleProfile,
    *,
    on_omitted: Callable[[AuthoredDelta, str], None] | None = None,
) -> Iterator[SavePlan]:
    """Yield ordered Save plans while sharing one stage occurrence index.

    Caches live only for this iterator's planning pass. Validation reconstructs
    the route and checks current authored content before any persistence.

    Args:
        stage: Current composed stage.
        baseline: Persisted before-images.
        deltas: Authored fields to classify.
        profile: Ordered batch routing profile.
        on_omitted: Optional callback for proven destination-data no-ops;
            receives the omitted delta and ``destination_data_unchanged``.

    Yields:
        One reviewed plan per non-omitted delta, in input order.
    """
    baseline_text = dict(baseline.layer_text)
    baseline_destinations: dict[str, Sdf.Layer | None] = {}
    changes = tuple(deltas)
    occurrences = _occurrence_index(stage, changes)
    detector = AssetStructureDetector()
    structures = {}
    routes: dict[tuple[str, str, str, str], RouteDecision] = {}
    destinations: dict[tuple[str, str], Sdf.Layer | None] = {}
    reachable: dict[str, set[str]] = {}
    declarations_cache: dict[str, tuple[object, ...]] = {}
    profile_json: str | None = None
    empty = RouteDecision("unmatched", "", "", "", "", "No route")
    for delta in changes:
        if delta.status != "candidate":
            yield SavePlan(delta, "", "", "", "", empty, "unsupported", delta.reason)
            continue
        sites = occurrences.get((delta.layer_identifier, delta.spec_path), ())
        if len(sites) != 1:
            yield SavePlan(delta, "", "", "", "", empty, "unresolved", "Source has no unique occurrence")
            continue
        prim_path, name = sites[0]
        prim = stage.GetPrimAtPath(prim_path)
        if prim_path not in structures:
            structures[prim_path] = detector.inspect(stage, prim_path)
        structure = structures[prim_path]
        profile_route = empty
        if structure.status == Eligibility.ELIGIBLE:
            route_key = (prim_path, name, delta.field, delta.operation)
            if route_key not in routes:
                routes[route_key] = _route_delta(
                    stage, structure, profile, prim, name, delta, baseline_text, baseline_destinations
                )
            profile_route = routes[route_key]
            if prim_path not in reachable:
                reachable[prim_path] = {
                    row.layer_identifier
                    for row in discover_destination_sites(
                        stage,
                        prim_path,
                        source_layer_identifier=structure.source_layer_identifier,
                        include_impact_paths=False,
                        _declarations_cache=declarations_cache,
                    )
                    if row.state in {"active", "empty"}
                }
        configured = None
        if profile_route.status == "base":
            configured = Sdf.Layer.Find(structure.base_layer_identifier)
        elif profile_route.status == "origin":
            configured = Sdf.Layer.Find(profile_route.destination)
        elif profile_route.status == "routed":
            destination_key = (profile_route.destination, structure.source_layer_identifier)
            if destination_key not in destinations:
                destinations[destination_key] = _target_layer(stage, *destination_key)
            configured = destinations[destination_key]
        direct_layer = delta.layer_identifier in reachable.get(prim_path, ()) and (
            not _source_is_allowed(stage, delta.layer_identifier, structure)
            or configured is not None
            and configured.identifier == delta.layer_identifier
        )
        if structure.status == Eligibility.ELIGIBLE and direct_layer:
            direct = RouteDecision("direct", "", "", "", "", "Edit is already in a validated destination layer")
            if profile_json is None:
                profile_json = profile.to_json()
            yield SavePlan(
                delta,
                prim_path,
                name,
                delta.layer_identifier,
                delta.spec_path,
                direct,
                "ready",
                "",
                profile_json,
            )
            continue
        if structure.status != Eligibility.ELIGIBLE or not _source_is_allowed(stage, delta.layer_identifier, structure):
            reason = (
                structure.reason
                if structure.status != Eligibility.ELIGIBLE
                else "Source is not the asset interface or scene root"
            )
            yield SavePlan(delta, prim_path, name, "", "", empty, "unresolved", reason)
            continue
        route = profile_route
        if route.status not in {"routed", "base", "origin"}:
            yield SavePlan(delta, prim_path, name, "", "", route, "unresolved", route.reason)
            continue
        layer = configured
        if layer is None:
            yield SavePlan(delta, prim_path, name, "", "", route, "unresolved", "Destination is absent or ambiguous")
            continue
        if layer.identifier not in baseline_text:
            yield SavePlan(
                delta, prim_path, name, "", "", route, "unresolved", "Destination was not captured in the baseline"
            )
            continue
        try:
            _, mapped = _save_mapping(prim, layer)
        except Exception as exc:
            yield SavePlan(delta, prim_path, name, "", "", route, "unresolved", str(exc))
            continue
        if profile_json is None:
            profile_json = profile.to_json()
        candidate = SavePlan(
            delta,
            prim_path,
            name,
            layer.identifier,
            str(mapped.AppendProperty(name) if name else mapped),
            route,
            "ready",
            "",
            profile_json,
            (f"{mapped}:apiSchemas:{route.schema_token}",) if route.schema_token else (),
        )
        if delta.field == "attributeSpec":
            source_layer = Sdf.Layer.Find(delta.layer_identifier)
            if layer.identifier not in baseline_destinations:
                try:
                    baseline_destinations[layer.identifier] = _clone(baseline_text[layer.identifier])
                except (KeyError, SaveConflictError):
                    baseline_destinations[layer.identifier] = None
            if (
                _destination_attribute_data_changed(
                    source_layer,
                    delta.spec_path,
                    layer,
                    candidate.target_spec_path,
                    baseline_destinations[layer.identifier],
                )
                is False
            ):
                # Destination data is unchanged. Keep the dirty source opinion
                # intact; skipping review never performs source cleanup.
                if on_omitted is not None:
                    on_omitted(delta, "destination_data_unchanged")
                continue
        mask = _stronger_mask(prim, candidate)
        if not mask and delta.field in {"timeSamples", "attributeSpec"}:
            source_layer = Sdf.Layer.Find(delta.layer_identifier)
            source_attr = source_layer.GetAttributeAtPath(delta.spec_path) if source_layer is not None else None
            if source_layer is not None and (
                delta.field == "timeSamples" or source_attr and source_attr.HasInfo("timeSamples")
            ):
                mask = _time_mapping_reason(prim, source_layer, layer)
        if mask:
            candidate = replace(candidate, status="unresolved", reason=mask)
        yield candidate


def _stronger_mask(prim: Usd.Prim, plan: SavePlan) -> str:
    """Find a stronger authored value that would hide the output site.

    Args:
        prim: Composed prim whose Pcp nodes supply strength order.
        plan: Candidate destination and selected source field.

    Returns:
        Masking reason, or an empty string when clear.
    """
    target_path = Sdf.Path(plan.target_spec_path)
    target_prim = str(target_path.GetPrimPath() if target_path.IsPropertyPath() else target_path)
    current = prim
    while current and current.IsValid() and current.GetPath() != Sdf.Path.absoluteRootPath:
        index = current.GetPrimIndex()
        sites: list[tuple[Sdf.Layer, Sdf.Path]] = []
        seen: set[tuple[str, str]] = set()
        if index is not None and index.IsValid():
            for node in _walk_nodes(index.rootNode):
                tree = node.layerStack.layerTree
                if tree is None:
                    continue
                for layer in _walk_layer_tree(tree):
                    mapped = Usd.EditTarget(layer, node).MapToSpecPath(prim.GetPath())
                    key = (layer.identifier, str(mapped))
                    if not mapped.isEmpty and key not in seen:
                        seen.add(key)
                        sites.append((layer, mapped))
        target = next(
            (
                position
                for position, (layer, mapped) in enumerate(sites)
                if layer.identifier == plan.target_layer_identifier and str(mapped) == target_prim
            ),
            None,
        )
        if target is not None:
            field = plan.delta.field
            if field == "attributeSpec":
                source_layer = Sdf.Layer.Find(plan.delta.layer_identifier)
                source_attr = source_layer.GetAttributeAtPath(plan.delta.spec_path) if source_layer else None
                value_fields = (
                    tuple(key for key in source_attr.ListInfoKeys() if key not in {"typeName", "custom", "variability"})
                    if source_attr
                    else ()
                )
            elif field == "primDefinition":
                value_fields = ("typeName",)
            else:
                value_fields = ("default", "timeSamples") if field in {"default", "timeSamples"} else (field,)
            for layer, mapped in sites[:target]:
                path = mapped.AppendProperty(plan.property_name) if plan.property_name else mapped
                opinion = layer.GetObjectAtPath(path)
                if opinion is None:
                    continue
                for authored_field in value_fields:
                    if not opinion.HasInfo(authored_field):
                        continue
                    if (
                        layer.identifier == plan.delta.layer_identifier
                        and str(path) == plan.delta.spec_path
                        and (authored_field == field or field in {"attributeSpec", "primDefinition"})
                    ):
                        continue
                    return f"Stronger {authored_field} in {layer.identifier} would mask destination"
            return ""
        current = current.GetParent()
    layer = Sdf.Layer.Find(plan.target_layer_identifier)
    if plan.route.status == "routed" and layer is not None:
        mapping = _declared_mapping(prim, layer)
        if mapping is not None and str(mapping.MapTargetToSource(prim.GetPath())) == target_prim:
            return ""
    return "Destination has no active composition mapping"


def _save_target(prim: Usd.Prim, layer: Sdf.Layer, spec_prim_path: str | None = None) -> tuple[object, Sdf.Path]:
    """Map a Save layer choice to its unique exact authored prim site.

    Args:
        prim: Composed prim to map.
        layer: Chosen layer.
        spec_prim_path: Existing source path when preserving that exact site.

    Returns:
        Active node and mapped prim path.

    Raises:
        SaveConflictError: If multiple distinct mapped sites remain.
    """
    matches = _target_nodes(prim, layer)
    if spec_prim_path is not None:
        matches = [(node, path) for node, path in matches if str(path) == spec_prim_path]
    chosen = _preferred_active_match(matches)
    if chosen is None:
        raise SaveConflictError(f"Expected one mapped Save occurrence in {layer.identifier}; found {len(matches)}")
    return chosen


def _time_mapping_reason(prim: Usd.Prim, source_layer: Sdf.Layer, destination_layer: Sdf.Layer) -> str:
    """Reject sample movement when composition applies different time offsets.

    Args:
        prim: Composed prim containing the attribute.
        source_layer: Layer with current authored samples.
        destination_layer: Proposed layer for those samples.

    Returns:
        Empty string for identical time maps, or an explicit reason.
    """
    if not _target_nodes(prim, destination_layer):
        rates = {layer.timeCodesPerSecond for layer in _save_layers(prim.GetStage()).values()}
        if len(rates) > 1:
            return "Inactive destination has differing time-code rates"
    source_mapping, _ = _save_mapping(prim, source_layer)
    destination_mapping, _ = _save_mapping(prim, destination_layer)
    source_offset = source_mapping.timeOffset
    destination_offset = destination_mapping.timeOffset
    if source_offset != destination_offset:
        return "Source and destination have different composition time offsets"
    return ""


def _set_default(source: Sdf.AttributeSpec, destination: Sdf.Layer, path: str) -> None:
    dest_path = Sdf.Path(path)
    parent = Sdf.CreatePrimInLayer(destination, dest_path.GetPrimPath())
    existing = destination.GetAttributeAtPath(dest_path)
    if existing is None:
        existing = Sdf.AttributeSpec(parent, dest_path.name, source.typeName, source.variability, source.custom)
    if existing.typeName != source.typeName:
        raise SaveConflictError(f"Destination type differs: {path}")
    existing.default = source.default


def _ensure_schema_token(layer: Sdf.Layer, prim_path: str, token: str) -> None:
    """Copy a required API token into the same output image as its field.

    Args:
        layer: Destination image to update.
        prim_path: Exact destination prim spec path.
        token: Applied API token required by the selected field.
    """
    prim = Sdf.CreatePrimInLayer(layer, prim_path)
    existing = prim.GetInfo("apiSchemas")
    if isinstance(existing, Sdf.TokenListOp):
        positive = (
            list(existing.explicitItems)
            + list(existing.prependedItems)
            + list(existing.addedItems)
            + list(existing.appendedItems)
        )
        if token in positive:
            return
        if existing.isExplicit:
            updated = Sdf.TokenListOp.CreateExplicit([*existing.explicitItems, token])
        else:
            updated = Sdf.TokenListOp.Create(
                prependedItems=[*existing.prependedItems, token],
                appendedItems=list(existing.appendedItems),
                deletedItems=[item for item in existing.deletedItems if item != token],
            )
            updated.addedItems = list(existing.addedItems)
            updated.orderedItems = list(existing.orderedItems)
    else:
        updated = Sdf.TokenListOp.Create(prependedItems=[token])
    prim.SetInfo("apiSchemas", updated)


def _mapped_relationship_paths(
    stage: Usd.Stage, plan: SavePlan, source: Sdf.RelationshipSpec, target_layer: Sdf.Layer
) -> dict[str, list[Sdf.Path]]:
    prim = stage.GetPrimAtPath(plan.composed_prim_path)
    source_layer = Sdf.Layer.Find(plan.delta.layer_identifier)
    if source_layer is None:
        raise SaveConflictError("Relationship source layer is unavailable")
    source_mapping, _ = _save_mapping(prim, source_layer)
    target_mapping, _ = _save_mapping(prim, target_layer)
    result: dict[str, list[Sdf.Path]] = {}
    for field in ("explicitItems", "prependedItems", "addedItems", "appendedItems", "deletedItems", "orderedItems"):
        mapped: list[Sdf.Path] = []
        for original in getattr(source.targetPathList, field):
            composed = source_mapping.MapSourceToTarget(original)
            destination = target_mapping.MapTargetToSource(composed) if not composed.isEmpty else Sdf.Path.emptyPath
            if destination.isEmpty or not destination.IsAbsolutePath():
                raise SaveConflictError(f"Relationship target cannot map into destination: {original}")
            mapped.append(destination.StripAllVariantSelections())
        result[field] = mapped
    return result


def _set_relationship(stage: Usd.Stage, plan: SavePlan, source: Sdf.RelationshipSpec, destination: Sdf.Layer) -> None:
    target_path = Sdf.Path(plan.target_spec_path)
    parent = Sdf.CreatePrimInLayer(destination, target_path.GetPrimPath())
    dest = destination.GetRelationshipAtPath(target_path)
    if dest is None:
        dest = Sdf.RelationshipSpec(parent, target_path.name, source.custom, source.variability)
    fields = _mapped_relationship_paths(stage, plan, source, Sdf.Layer.Find(plan.target_layer_identifier))
    editor = dest.targetPathList
    existing_op = dest.GetInfo("targetPaths")
    prior = tuple(existing_op.ApplyOperations([]))
    mapped = Sdf.PathListOp()
    if source.targetPathList.isExplicit:
        mapped.explicitItems = fields["explicitItems"]
    else:
        for field in ("prependedItems", "addedItems", "appendedItems", "deletedItems", "orderedItems"):
            setattr(mapped, field, fields[field])
    combined = tuple(mapped.ApplyOperations(list(prior)))
    old_deleted = tuple(editor.deletedItems)
    dest_explicit = editor.isExplicit
    editor.ClearEdits()
    if source.targetPathList.isExplicit or dest_explicit:
        editor.explicitItems = list(combined)
    else:
        # Preserve local weaker targets while applying the stronger source
        # list operation. Retain deletes so deeper composition stays masked.
        editor.prependedItems = list(combined)
        editor.deletedItems = list(dict.fromkeys((*old_deleted, *fields["deletedItems"])))
        editor.orderedItems = [item for item in fields["orderedItems"] if item in combined]


def _clear_relationship(layer: Sdf.Layer, path: str) -> None:
    spec = layer.GetRelationshipAtPath(path)
    if spec is None or not spec.HasInfo("targetPaths"):
        raise SaveConflictError(f"Source relationship list changed: {path}")
    spec.targetPathList.ClearEdits()


def _clear_default(layer: Sdf.Layer, path: str) -> None:
    spec = layer.GetAttributeAtPath(path)
    if spec is None or not spec.HasInfo("default"):
        raise SaveConflictError(f"Source default changed: {path}")
    spec.ClearInfo("default")


def _copy_attribute_spec(stage: Usd.Stage, plan: SavePlan, source: Sdf.Layer, destination: Sdf.Layer) -> None:
    """Overlay a reviewed complete authored attribute onto one destination.

    Args:
        stage: Current stage for sample time-map verification.
        plan: Reviewed source and destination spec sites.
        source: Live source layer.
        destination: Destination output image.

    Raises:
        SaveConflictError: If the source changed or the destination cannot accept the attribute.
    """
    authored = source.GetAttributeAtPath(plan.delta.spec_path)
    if authored is None or _attribute_spec_text(source, plan.delta.spec_path) != plan.delta.after_text:
        raise SaveConflictError("Source attribute spec changed after review")
    reason = _attribute_spec_reason(None, authored)
    if reason:
        raise SaveConflictError(reason)
    target_path = Sdf.Path(plan.target_spec_path)
    parent = Sdf.CreatePrimInLayer(destination, target_path.GetPrimPath())
    target = destination.GetPropertyAtPath(target_path)
    if target is None:
        target = Sdf.AttributeSpec(parent, target_path.name, authored.typeName, authored.variability, authored.custom)
    if not isinstance(target, Sdf.AttributeSpec) or target.typeName != authored.typeName:
        raise SaveConflictError("Destination attribute type differs")
    # The source declaration travels with the complete authored spec. A
    # schema-created source can be noncustom even when the older destination
    # attribute was created as custom by a generator.
    target.SetInfo("custom", authored.custom)
    target.SetInfo("variability", authored.variability)
    if authored.HasInfo("timeSamples"):
        source_layer = Sdf.Layer.Find(plan.delta.layer_identifier)
        target_layer = Sdf.Layer.Find(plan.target_layer_identifier)
        if source_layer is None or target_layer is None:
            raise SaveConflictError("Time-sample layer is unavailable")
        reason = _time_mapping_reason(stage.GetPrimAtPath(plan.composed_prim_path), source_layer, target_layer)
        if reason:
            raise SaveConflictError(reason)
    for field in authored.ListInfoKeys():
        if field in {"typeName", "custom", "variability"}:
            continue
        value = _overlaid_field_value(authored, target, field)
        if field == "timeSamples":
            for time in destination.ListTimeSamplesForPath(target_path):
                destination.EraseTimeSample(target_path, time)
            for time, sample in value.items():
                destination.SetTimeSample(target_path, time, sample)
        else:
            target.SetInfo(field, value)


def _copy_selected_field(stage: Usd.Stage, plan: SavePlan, source: Sdf.Layer, destination: Sdf.Layer) -> None:
    """Copy only the reviewed authored field into one destination image.

    Args:
        stage: Stage used for relationship path remapping.
        plan: Exact reviewed source and destination sites.
        source: Live source layer containing the selected field.
        destination: Destination output or live layer.

    Raises:
        SaveConflictError: If the selected field changed or cannot be copied safely.
    """
    field = plan.delta.field
    if field == "attributeSpec":
        _copy_attribute_spec(stage, plan, source, destination)
        return
    source_spec = source.GetObjectAtPath(plan.delta.spec_path)
    if field == "primDefinition":
        if (
            not isinstance(source_spec, Sdf.PrimSpec)
            or source_spec.specifier != Sdf.SpecifierDef
            or repr(source_spec.typeName) != plan.delta.after_text
        ):
            raise SaveConflictError("Source prim definition changed after review")
        target = Sdf.CreatePrimInLayer(destination, plan.target_spec_path)
        if target.typeName and target.typeName != source_spec.typeName:
            raise SaveConflictError("Destination prim type differs")
        target.typeName = source_spec.typeName
        target.specifier = Sdf.SpecifierDef
        return
    if field == "apiSchemas" and plan.delta.operation.startswith("delete:"):
        token = plan.delta.operation.removeprefix("delete:")
        target = Sdf.CreatePrimInLayer(destination, plan.target_spec_path)
        existing = target.GetInfo("apiSchemas") or Sdf.TokenListOp()
        positive = set(existing.GetAddedOrExplicitItems())
        if (
            token not in positive
            and plan.target_layer_identifier == plan.delta.layer_identifier
            and plan.target_spec_path == plan.delta.spec_path
        ):
            return
        if token in positive:
            updated = (
                Sdf.TokenListOp.CreateExplicit(
                    [value for value in existing.GetAddedOrExplicitItems() if value != token]
                )
                if existing.isExplicit
                else Sdf.TokenListOp.Create(
                    prependedItems=[value for value in existing.prependedItems if value != token],
                    appendedItems=[value for value in existing.appendedItems if value != token],
                    deletedItems=[value for value in existing.deletedItems if value != token],
                )
            )
            if not existing.isExplicit:
                updated.addedItems = [value for value in existing.addedItems if value != token]
                updated.orderedItems = [value for value in existing.orderedItems if value != token]
        else:
            updated = Sdf.TokenListOp.Create(
                prependedItems=list(existing.prependedItems),
                appendedItems=list(existing.appendedItems),
                deletedItems=list(dict.fromkeys((*existing.deletedItems, token))),
            )
            updated.addedItems = list(existing.addedItems)
            updated.orderedItems = list(existing.orderedItems)
        target.SetInfo("apiSchemas", updated)
        return
    if source_spec is None or not source_spec.HasInfo(field):
        raise SaveConflictError(f"Source field vanished: {plan.delta.spec_path}:{field}")
    if field == "apiSchemas" and plan.delta.operation.startswith("apply:"):
        token = plan.delta.operation.removeprefix("apply:")
        if token not in source_spec.GetInfo(field).GetAddedOrExplicitItems():
            raise SaveConflictError(f"Source API application changed: {token}")
        _ensure_schema_token(destination, plan.target_spec_path, token)
        return
    if _fields_at_path(source, plan.delta.spec_path).get(field) != plan.delta.after_text:
        raise SaveConflictError(f"Source field changed: {plan.delta.spec_path}:{field}")
    if field == "default":
        if not isinstance(source_spec, Sdf.AttributeSpec):
            raise SaveConflictError("Default field is not an attribute")
        _set_default(source_spec, destination, plan.target_spec_path)
        return
    if field == "targetPaths":
        if not isinstance(source_spec, Sdf.RelationshipSpec):
            raise SaveConflictError("Target paths are not a relationship")
        _set_relationship(stage, plan, source_spec, destination)
        return
    target_path = Sdf.Path(plan.target_spec_path)
    parent = Sdf.CreatePrimInLayer(
        destination, target_path.GetPrimPath() if target_path.IsPropertyPath() else target_path
    )
    if target_path.IsPropertyPath():
        target_spec = destination.GetPropertyAtPath(target_path)
        if target_spec is None and isinstance(source_spec, Sdf.AttributeSpec):
            target_spec = Sdf.AttributeSpec(
                parent, target_path.name, source_spec.typeName, source_spec.variability, source_spec.custom
            )
        elif target_spec is None and isinstance(source_spec, Sdf.RelationshipSpec):
            target_spec = Sdf.RelationshipSpec(parent, target_path.name, source_spec.custom, source_spec.variability)
        if target_spec is None or type(target_spec) is not type(source_spec):
            raise SaveConflictError("Destination property kind differs")
        if isinstance(source_spec, Sdf.AttributeSpec) and target_spec.typeName != source_spec.typeName:
            raise SaveConflictError("Destination attribute type differs")
    else:
        target_spec = parent
    if field == "timeSamples":
        if not isinstance(source_spec, Sdf.AttributeSpec):
            raise SaveConflictError("Time samples are not an attribute")
        source_layer = Sdf.Layer.Find(plan.delta.layer_identifier)
        target_layer = Sdf.Layer.Find(plan.target_layer_identifier)
        if source_layer is None or target_layer is None:
            raise SaveConflictError("Time-sample layer is unavailable")
        reason = _time_mapping_reason(stage.GetPrimAtPath(plan.composed_prim_path), source_layer, target_layer)
        if reason:
            raise SaveConflictError(reason)
        samples = source_spec.GetInfo("timeSamples")
        if str(source_spec.typeName).lower().startswith("asset") or not _field_value_is_portable(samples):
            raise SaveConflictError("Time samples contain paths needing relocation")
        for time in destination.ListTimeSamplesForPath(target_path):
            destination.EraseTimeSample(target_path, time)
        for time, value in samples.items():
            destination.SetTimeSample(target_path, time, value)
    else:
        value = source_spec.GetInfo(field)
        if field not in (_PROPERTY_METADATA_FIELDS if target_path.IsPropertyPath() else _PRIM_METADATA_FIELDS):
            raise SaveConflictError(f"No safe adapter for field: {field}")
        if not _field_value_is_portable(value):
            raise SaveConflictError("Metadata contains paths needing relocation")
        target_spec.SetInfo(field, _overlaid_field_value(source_spec, target_spec, field))


def _remove_source_attribute(layer: Sdf.Layer, path: str) -> None:
    """Remove one exact authored attribute spec after its destination is safe.

    Args:
        layer: Source output image or live layer.
        path: Exact authored attribute spec path.

    Raises:
        SaveConflictError: If the source attribute changed after review.
    """
    sdf_path = Sdf.Path(path)
    parent = layer.GetPrimAtPath(sdf_path.GetPrimPath())
    if parent is None or layer.GetAttributeAtPath(sdf_path) is None:
        raise SaveConflictError(f"Source attribute spec changed: {path}")
    del parent.properties[sdf_path.name]


def _clear_source_field(layer: Sdf.Layer, plan: SavePlan) -> None:
    """Remove a selected opinion while preserving unselected API applications.

    Args:
        layer: Source layer or its cleanup image.
        plan: Selected opinion and dependency information.
    """
    if plan.delta.field == "primDefinition":
        spec = layer.GetPrimAtPath(plan.delta.spec_path)
        if spec is not None:
            spec.ClearInfo("typeName")
            spec.ClearInfo("specifier")
        return
    if plan.delta.field != "apiSchemas" or not plan.delta.operation.startswith(("apply:", "delete:")):
        _clear_selected_field(layer, plan.delta.spec_path, plan.delta.field)
        return
    spec = layer.GetPrimAtPath(plan.delta.spec_path)
    if spec is None or not spec.HasInfo("apiSchemas"):
        return
    token = plan.delta.operation.split(":", 1)[1]
    operation = spec.GetInfo("apiSchemas")
    updated = Sdf.TokenListOp()
    fields = (
        ("explicitItems",)
        if operation.isExplicit
        else ("prependedItems", "addedItems", "appendedItems", "deletedItems", "orderedItems")
    )
    for field in fields:
        setattr(updated, field, [value for value in getattr(operation, field) if value != token])
    if not updated.isExplicit and not updated.GetAppliedItems() and not updated.deletedItems:
        spec.ClearInfo("apiSchemas")
    else:
        spec.SetInfo("apiSchemas", updated)


def _clear_selected_field(layer: Sdf.Layer, path: str, field: str) -> None:
    """Clear one authored field while preserving every unrelated opinion.

    Args:
        layer: Source output or live layer.
        path: Exact source spec path.
        field: Selected authored field key.

    Raises:
        SaveConflictError: If the selected source field changed after review.
    """
    spec = layer.GetObjectAtPath(path)
    if spec is None or not spec.HasInfo(field):
        raise SaveConflictError(f"Source field changed: {path}:{field}")
    if field == "targetPaths":
        _clear_relationship(layer, path)
    elif field == "timeSamples":
        for time in layer.ListTimeSamplesForPath(Sdf.Path(path)):
            layer.EraseTimeSample(Sdf.Path(path), time)
    elif field == "default":
        _clear_default(layer, path)
    else:
        spec.ClearInfo(field)


def _prune_new_source_property(layer: Sdf.Layer, path: str, baseline_text: str) -> None:
    original = _clone(baseline_text)
    if original.GetPropertyAtPath(path) is not None:
        return
    sdf_path = Sdf.Path(path)
    spec = layer.GetPropertyAtPath(sdf_path)
    if spec is None or set(spec.ListInfoKeys()) - {"typeName", "custom", "variability"}:
        return
    parent = layer.GetPrimAtPath(sdf_path.GetPrimPath())
    if parent is not None and sdf_path.name in parent.properties:
        del parent.properties[sdf_path.name]


def _assert_live(stage: Usd.Stage, validated: ValidatedSave) -> None:
    if tuple(sorted(str(path) for path in stage.GetLoadSet())) != validated.baseline.load_set:
        raise SaveConflictError("Payload load state changed")
    if tuple(sorted(stage.GetMutedLayers())) != validated.baseline.muted_layers:
        raise SaveConflictError("Muted layer set changed")
    current = _save_layers(stage, validated.baseline)
    if _context_digest(stage) != validated.context_digest:
        raise SaveConflictError("Stage composition or authoring context changed after review")
    for identifier, text in validated.live_text:
        if identifier not in current or current[identifier].ExportToString() != text:
            raise SaveConflictError(f"Layer changed after review: {identifier}")
    for identifier, digest in validated.disk_digests:
        layer = current[identifier]
        if _digest(_disk_bytes(layer, validated.storage)) != digest:
            raise SaveConflictError(f"On-disk layer changed after review: {identifier}")


def validate_targeted_save(
    stage: Usd.Stage,
    baseline: AuthoringBaseline,
    plans: Iterable[SavePlan],
    selected_ids: Iterable[str],
    *,
    overrides: dict[str, str] | None = None,
    can_save: Callable[[Sdf.Layer], bool] | None = None,
    storage: PersistenceBackend | None = None,
) -> ValidatedSave:
    """Build persisted images from baseline plus selected supported fields.

    A selected source field is removed in the source output after its destination
    image is persisted, so an older interface override cannot mask new value.

    Args:
        stage: Current composed stage.
        baseline: Persisted before-images.
        plans: Reviewed route candidates.
        selected_ids: Exact authored delta IDs to persist.
        overrides: Optional reviewed field-to-layer destination overrides.
        can_save: Optional host lock and permission policy.
        storage: Backend used for byte-exact revision and persistence checks.

    Returns:
        Immutable destination and cleanup images validated for persistence.

    Raises:
        SaveConflictError: If the selection, storage revision, mapping, or permissions changed after review.
    """
    if storage is not None and baseline.storage is not None and storage is not baseline.storage:
        raise SaveConflictError("Storage backend differs from baseline capture")
    backend = _storage(storage or baseline.storage)
    selections = set(selected_ids)
    chosen = tuple(plan for plan in plans if plan.delta.id in selections)
    if overrides:
        if not set(overrides).issubset(selections):
            raise SaveConflictError("Override refers to an unselected field")
        adjusted = []
        for plan in chosen:
            target = overrides.get(plan.delta.id)
            if target is None:
                adjusted.append(plan)
                continue
            prim = stage.GetPrimAtPath(plan.composed_prim_path)
            layer = Sdf.Layer.Find(target)
            if not prim or layer is None or layer not in stage.GetUsedLayers():
                raise SaveConflictError("Override destination is not composed")
            _, mapped = _save_target(prim, layer)
            adjusted.append(
                replace(
                    plan,
                    target_layer_identifier=layer.identifier,
                    target_spec_path=str(mapped.AppendProperty(plan.property_name) if plan.property_name else mapped),
                )
            )
        chosen = tuple(adjusted)
    if len(chosen) != len(selections) or any(plan.status != "ready" for plan in chosen):
        raise SaveConflictError("Selection includes an unresolved or absent field")
    if not chosen:
        raise SaveConflictError("No fields selected")
    live = _save_layers(stage, baseline)
    baseline_text = dict(baseline.layer_text)
    revisions = dict(baseline.disk_digests)
    involved = {item.delta.layer_identifier for item in chosen} | {item.target_layer_identifier for item in chosen}
    persisted_text = dict(baseline_text)
    if baseline.review_layer_text:
        reviewed = dict(baseline.review_layer_text)
        destinations = {item.target_layer_identifier for item in chosen}
        sources = {item.delta.layer_identifier for item in chosen}
        for identifier in involved:
            layer = live.get(identifier)
            if layer is None:
                raise SaveConflictError(f"Selected layer is no longer loaded: {identifier}")
            if identifier in destinations - sources and not _layer_images_equal(
                layer.ExportToString(), reviewed.get(identifier)
            ):
                raise SaveConflictError(f"Destination changed after review: {identifier}")
            contents = backend.read_bytes(layer)
            text = _decode_layer_image(_persisted_location(layer), contents)
            # A destination loaded for review must still match storage. Source
            # layers deliberately contain pending edits; only selected opinions
            # are applied to their freshly read persisted image.
            if identifier in destinations - sources and not _layer_images_equal(text, reviewed.get(identifier)):
                raise SaveConflictError(f"Destination differs from the loaded review layer: {identifier}")
            persisted_text[identifier] = text
            revisions[identifier] = _digest(contents)
    images = {identifier: _clone(persisted_text[identifier]) for identifier in involved}
    origin_baselines: dict[str, Sdf.Layer | None] = {
        identifier: _clone(baseline_text[identifier]) for identifier in involved
    }
    sites_by_prim: dict[str, dict[str, object]] = {}
    declarations_cache: dict[str, tuple[object, ...]] = {}
    for item in chosen:
        structure = AssetStructureDetector().inspect(stage, item.composed_prim_path)
        if structure.status != Eligibility.ELIGIBLE:
            raise SaveConflictError("Asset structure changed or is not eligible")
        if item.composed_prim_path not in sites_by_prim:
            sites_by_prim[item.composed_prim_path] = {
                row.layer_identifier: row
                for row in discover_destination_sites(
                    stage,
                    item.composed_prim_path,
                    source_layer_identifier=structure.source_layer_identifier,
                    include_impact_paths=False,
                    _declarations_cache=declarations_cache,
                )
            }
        site = sites_by_prim[item.composed_prim_path].get(item.target_layer_identifier)
        declared_path = ""
        if (
            item.route.status == "routed"
            and item.profile_json
            and (site is None or site.state not in {"active", "empty"})
        ):
            expected_layer = _target_layer(stage, item.route.destination, structure.source_layer_identifier)
            if expected_layer is not None and expected_layer.identifier == item.target_layer_identifier:
                mapping = _declared_mapping(stage.GetPrimAtPath(item.composed_prim_path), expected_layer)
                if mapping is not None:
                    mapped = mapping.MapTargetToSource(Sdf.Path(item.composed_prim_path))
                    declared_path = str(mapped.AppendProperty(item.property_name) if item.property_name else mapped)
        if declared_path != item.target_spec_path and (
            site is None
            or site.state not in {"active", "empty"}
            or str(
                Sdf.Path(site.spec_prim_path).AppendProperty(item.property_name)
                if item.property_name
                else Sdf.Path(site.spec_prim_path)
            )
            != item.target_spec_path
        ):
            raise SaveConflictError("Destination has no unique active mapping for this property")
        direct = (
            item.route.status == "direct"
            and item.delta.layer_identifier == item.target_layer_identifier
            and item.delta.spec_path == item.target_spec_path
        )
        source_site = sites_by_prim[item.composed_prim_path].get(item.delta.layer_identifier)
        source_is_mapped = (
            source_site is not None
            and source_site.state in {"active", "empty"}
            and str(
                Sdf.Path(source_site.spec_prim_path).AppendProperty(item.property_name)
                if item.property_name
                else Sdf.Path(source_site.spec_prim_path)
            )
            == item.delta.spec_path
        )
        if not direct and not _source_is_allowed(stage, item.delta.layer_identifier, structure):
            if item.route.status != "direct" or not source_is_mapped:
                raise SaveConflictError("Source is not the asset interface, scene root, or direct mapped layer")
        if item.profile_json and item.route.status != "direct":
            profile = RuleProfile.from_json(item.profile_json)
            route = _route_delta(
                stage,
                structure,
                profile,
                stage.GetPrimAtPath(item.composed_prim_path),
                item.property_name,
                item.delta,
                baseline_text,
                origin_baselines,
            )
            if route != item.route:
                raise SaveConflictError("Profile routing changed after review")
        if not direct and item.route.status not in {"routed", "base", "origin", "direct"}:
            raise SaveConflictError("Destination has no supported property route")
        if not direct:
            prim = stage.GetPrimAtPath(item.composed_prim_path)
            mask = _stronger_mask(prim, item)
            if mask:
                raise SaveConflictError(mask)
        if item.delta.field in {"timeSamples", "attributeSpec"}:
            source_layer = Sdf.Layer.Find(item.delta.layer_identifier)
            source_attr = source_layer.GetAttributeAtPath(item.delta.spec_path) if source_layer else None
            if item.delta.field == "attributeSpec" and (source_attr is None or not source_attr.HasInfo("timeSamples")):
                continue
            destination_layer = Sdf.Layer.Find(item.target_layer_identifier)
            if source_layer is None or destination_layer is None:
                raise SaveConflictError("Time-sample layer is unavailable")
            reason = _time_mapping_reason(stage.GetPrimAtPath(item.composed_prim_path), source_layer, destination_layer)
            if reason:
                raise SaveConflictError(reason)
    for identifier in involved:
        layer = live.get(identifier)
        if layer is None or identifier not in revisions:
            raise SaveConflictError(f"Layer is not a baseline file: {identifier}")
        if (
            not layer.permissionToEdit
            or not layer.permissionToSave
            or not backend.can_write(layer)
            or (can_save and not can_save(layer))
        ):
            raise SaveConflictError(f"Layer is protected: {identifier}")
        if _digest(_disk_bytes(layer, backend)) != revisions[identifier]:
            raise SaveConflictError(f"On-disk layer changed since baseline: {identifier}")
    destinations = {item.target_layer_identifier for item in chosen}
    dependencies = {identifier: set() for identifier in sorted(destinations)}
    for item in chosen:
        source = item.delta.layer_identifier
        if source in destinations and source != item.target_layer_identifier:
            dependencies[source].add(item.target_layer_identifier)
    try:
        destination_order = tuple(TopologicalSorter(dependencies).static_order())
    except CycleError as exc:
        raise SaveConflictError("Selected layer moves form a cycle; save one direction at a time") from exc
    cleanup_needed: set[str] = set()
    for item in chosen:
        if item.delta.field == "apiSchemas":
            if (
                _fields_at_path(live[item.delta.layer_identifier], item.delta.spec_path).get("apiSchemas")
                != item.delta.after_text
            ):
                raise SaveConflictError("Source API applications changed after review")
        _copy_selected_field(stage, item, live[item.delta.layer_identifier], images[item.target_layer_identifier])
        if item.route.schema_token and not item.delta.operation.startswith("delete:"):
            _ensure_schema_token(
                images[item.target_layer_identifier],
                str(Sdf.Path(item.target_spec_path).GetPrimPath()),
                item.route.schema_token,
            )
        if item.delta.layer_identifier != item.target_layer_identifier or item.delta.spec_path != item.target_spec_path:
            old = images[item.delta.layer_identifier].GetObjectAtPath(item.delta.spec_path)
            if item.delta.field == "attributeSpec" and isinstance(old, Sdf.AttributeSpec):
                _remove_source_attribute(images[item.delta.layer_identifier], item.delta.spec_path)
                cleanup_needed.add(item.delta.layer_identifier)
            elif old is not None and old.HasInfo(item.delta.field):
                _clear_source_field(images[item.delta.layer_identifier], item)
                cleanup_needed.add(item.delta.layer_identifier)
    # Persist each moved opinion's destination before an image that removes its
    # source, including layers that also retain selected in-place edits.
    output = tuple((identifier, images[identifier].ExportToString()) for identifier in destination_order)
    cleanup = tuple(
        (identifier, images[identifier].ExportToString()) for identifier in sorted(cleanup_needed - destinations)
    )
    for identifier, text in (*output, *cleanup):
        _encode_layer_image(
            _persisted_location(live[identifier]), text, existing_bytes=backend.read_bytes(live[identifier])
        )
    return ValidatedSave(
        stage,
        baseline,
        chosen,
        tuple((identifier, live[identifier].ExportToString()) for identifier in sorted(involved)),
        tuple((identifier, revisions[identifier]) for identifier in sorted(involved)),
        output,
        cleanup,
        _context_digest(stage),
        can_save,
        backend,
    )


def _encode_layer_image(
    path: str | Path, text: str, format_id: str | None = None, *, existing_bytes: bytes | None = None
) -> bytes:
    """Encode an exact layer image in its existing USD file format.

    Args:
        path: Existing or proposed USD file path or opaque URL.
        text: USDA layer image to encode.
        format_id: Explicit usda or usdc for a proposed .usd file.
        existing_bytes: Current stored image used to detect a .usd crate.

    Returns:
        Encoded USD bytes in the selected format.

    Raises:
        SaveConflictError: If the requested USD format is invalid or the layer image cannot be encoded.
    """
    suffix = _file_suffix(path)
    if suffix not in {".usda", ".usdc", ".usd"}:
        raise SaveConflictError(f"Unsupported USD file format: {suffix}")
    if format_id is None:
        if suffix == ".usd":
            if existing_bytes is None and isinstance(path, Path) and path.exists():
                existing_bytes = path.read_bytes()
            if existing_bytes is None:
                raise SaveConflictError("New .usd output requires an explicit USD format")
            format_id = "usdc" if existing_bytes.startswith(b"PXR-USDC") else "usda"
        else:
            format_id = suffix[1:]
    if format_id not in {"usda", "usdc"}:
        raise SaveConflictError(f"Unsupported underlying USD format: {format_id}")
    if suffix != ".usd" and format_id != suffix[1:]:
        raise SaveConflictError("USD file extension and requested format differ")
    descriptor, temporary = tempfile.mkstemp(suffix=suffix)
    os.close(descriptor)
    try:
        if not _clone(text).Export(temporary, args={"format": format_id}):
            raise SaveConflictError(f"Could not encode USD layer: {path}")
        return Path(temporary).read_bytes()
    finally:
        os.unlink(temporary)


def persist_live_layer_if_revision(
    layer: Sdf.Layer, expected_digest: str, *, storage: PersistenceBackend | None = None
) -> None:
    """Persist one unresolved live layer only at its reviewed storage revision.

    Args:
        layer: Dirty file-backed layer whose opinions must remain in place.
        expected_digest: SHA-256 of its persisted bytes when review was prepared.
        storage: Local or remote persistence provider.

    Raises:
        SaveConflictError: If storage changed or the written layer cannot reload.
    """
    backend = _storage(storage)
    if not layer.permissionToSave or not backend.can_write(layer):
        raise SaveConflictError(f"Layer is protected: {layer.identifier}")
    before = backend.read_bytes(layer)
    if _digest(before) != expected_digest:
        raise SaveConflictError(f"Layer changed on storage since review: {layer.identifier}")
    output = _encode_layer_image(_persisted_location(layer), layer.ExportToString(), existing_bytes=before)
    backend.replace_if_revision(layer, expected_digest, output)
    if backend.read_bytes(layer) != output:
        raise SaveConflictError(f"Stored output did not verify: {layer.identifier}")
    if not layer.Reload(force=True):
        raise SaveConflictError(f"Saved layer could not reload: {layer.identifier}")


def _atomic_write(path: Path, contents: bytes) -> None:
    if not (stat.S_IMODE(path.stat().st_mode) & 0o222):
        raise PermissionError(f"Layer file is read-only: {path}")
    descriptor, temp_name = tempfile.mkstemp(prefix=f".{path.name}.authoring-", dir=path.parent)
    try:
        os.chmod(temp_name, stat.S_IMODE(path.stat().st_mode))
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(contents)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_name, path)
        if os.name != "nt":
            directory = os.open(path.parent, os.O_RDONLY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
    finally:
        if os.path.exists(temp_name):
            os.unlink(temp_name)


def _persist(
    validated: ValidatedSave,
    already: tuple[str, ...] = (),
    *,
    storage: PersistenceBackend | None = None,
) -> SaveResult:
    backend = storage or validated.storage
    live = _save_layers(validated.stage, validated.baseline)
    persisted = list(already)
    persisted_digests = {identifier: _digest(backend.read_bytes(live[identifier])) for identifier in already}
    expected = dict(validated.disk_digests)
    for identifier, text in (*validated.output_text, *validated.cleanup_text):
        if identifier in persisted:
            continue
        bytes_out: bytes | None = None
        try:
            layer = live[identifier]
            if (
                not layer.permissionToEdit
                or not layer.permissionToSave
                or not backend.can_write(layer)
                or (validated.can_save and not validated.can_save(layer))
            ):
                raise SaveConflictError(f"Layer is protected: {identifier}")
            current = backend.read_bytes(layer)
            if _digest(current) != expected[identifier]:
                raise SaveConflictError(f"Stored layer changed since review: {identifier}")
            bytes_out = _encode_layer_image(_persisted_location(layer), text, existing_bytes=current)
            if _digest(backend.read_bytes(layer)) != expected[identifier]:
                raise SaveConflictError(f"Stored layer changed during save: {identifier}")
            backend.replace_if_revision(layer, expected[identifier], bytes_out)
            if backend.read_bytes(layer) != bytes_out:
                raise SaveConflictError(f"Stored output did not verify: {identifier}")
            persisted.append(identifier)
            persisted_digests[identifier] = _digest(bytes_out)
        except Exception:
            # A backend can report failure after the exact output became durable.
            # Only confirmed byte-identical output enters the recovery token. Preserve
            # the token for every failure category because earlier layers can already
            # be durable, including when this failure reports internal error or data loss.
            if bytes_out is not None and identifier not in persisted:
                try:
                    if backend.read_bytes(live[identifier]) == bytes_out:
                        persisted.append(identifier)
                        persisted_digests[identifier] = _digest(bytes_out)
                except Exception:
                    pass
            return SaveResult(
                tuple(persisted),
                (identifier,),
                SaveRecovery(validated, tuple(persisted), tuple(sorted(persisted_digests.items()))),
                None,
            )
    before_live = dict(validated.live_text)
    try:
        for item in validated.selected:
            _copy_selected_field(
                validated.stage, item, live[item.delta.layer_identifier], live[item.target_layer_identifier]
            )
            if item.route.schema_token and not item.delta.operation.startswith("delete:"):
                _ensure_schema_token(
                    live[item.target_layer_identifier],
                    str(Sdf.Path(item.target_spec_path).GetPrimPath()),
                    item.route.schema_token,
                )
            if (
                item.delta.layer_identifier != item.target_layer_identifier
                or item.delta.spec_path != item.target_spec_path
            ):
                if item.delta.field == "attributeSpec":
                    _remove_source_attribute(live[item.delta.layer_identifier], item.delta.spec_path)
                else:
                    _clear_source_field(live[item.delta.layer_identifier], item)
                    _prune_new_source_property(
                        live[item.delta.layer_identifier],
                        item.delta.spec_path,
                        dict(validated.baseline.layer_text)[item.delta.layer_identifier],
                    )
    except Exception:
        for identifier, text in before_live.items():
            live[identifier].ImportFromString(text)
        return SaveResult(
            tuple(persisted),
            ("live-layer-update",),
            SaveRecovery(validated, tuple(persisted), tuple(sorted(persisted_digests.items()))),
            None,
        )
    # Reload only exact persisted live images, preserving unrelated deferred edits.
    persisted_images = dict((*validated.output_text, *validated.cleanup_text))
    for identifier in persisted:
        layer = live[identifier]
        local_path = Path(layer.realPath)
        if (
            local_path.is_file()
            and _digest(local_path.read_bytes()) == persisted_digests[identifier]
            and _layer_images_equal(layer.ExportToString(), persisted_images[identifier])
        ):
            layer.Reload(force=True)
    texts = dict(validated.baseline.layer_text)
    revisions = dict(validated.baseline.disk_digests)
    for identifier, text in (*validated.output_text, *validated.cleanup_text):
        texts[identifier] = text
        revisions[identifier] = persisted_digests[identifier]
    checkpoint = AuthoringBaseline(
        tuple(sorted(texts.items())),
        tuple(sorted(revisions.items())),
        validated.baseline.load_set,
        validated.baseline.muted_layers,
        backend,
        _carry_verified_clean_tokens(validated.stage, validated.baseline, texts),
    )
    if validated.baseline.review_layer_text:
        checkpoint = replace(
            AuthoringBaseline.capture_live(validated.stage, storage=backend),
            disk_digests=tuple(sorted(revisions.items())),
        )
    return SaveResult(tuple(persisted), (), None, checkpoint)


def commit_targeted_save(
    stage: Usd.Stage,
    validated: ValidatedSave,
    *,
    write_file: Callable[[Path, bytes], None] = _atomic_write,
    storage: PersistenceBackend | None = None,
) -> SaveResult:
    """Persist destination files before removing selected interface overrides.

    Args:
        stage: Stage used to validate the save.
        validated: Frozen selection and output images.
        write_file: Legacy local writer injection for fault tests.
        storage: Backend retained from validation, or the same explicit backend.

    Returns:
        Per-layer outcome, recovery token, and successful checkpoint.

    Raises:
        SaveConflictError: If the stage, storage backend, or reviewed live state changed.
    """
    if stage is not validated.stage:
        raise SaveConflictError("Stage changed after review")
    if storage is not None and storage is not validated.storage:
        raise SaveConflictError("Storage backend changed after review")
    if write_file is not _atomic_write and not isinstance(validated.storage, LocalPersistenceBackend):
        raise SaveConflictError("Local writer injection cannot replace remote storage")
    _assert_live(stage, validated)
    backend = LocalPersistenceBackend(write_file) if write_file is not _atomic_write else validated.storage
    return _persist(validated, storage=backend)


def retry_targeted_save(
    recovery: SaveRecovery,
    *,
    write_file: Callable[[Path, bytes], None] = _atomic_write,
    storage: PersistenceBackend | None = None,
) -> SaveResult:
    """Continue after a partial persistence, if every prior image is intact.

    Args:
        recovery: Partial save token with confirmed output revisions.
        write_file: Legacy local writer injection for fault tests.
        storage: Same backend retained by the recovery token.

    Returns:
        Updated per-layer outcome and checkpoint on success.

    Raises:
        SaveConflictError: If the recovery storage, persisted outputs, or live stage changed.
    """
    validated = recovery.validated
    if storage is not None and storage is not validated.storage:
        raise SaveConflictError("Storage backend changed during recovery")
    if write_file is not _atomic_write and not isinstance(validated.storage, LocalPersistenceBackend):
        raise SaveConflictError("Local writer injection cannot replace remote storage")
    backend = LocalPersistenceBackend(write_file) if write_file is not _atomic_write else validated.storage
    live = _save_layers(validated.stage, validated.baseline)
    confirmed = dict(recovery.persisted_digests)
    for identifier in recovery.persisted:
        if _digest(_disk_bytes(live[identifier], backend)) != confirmed[identifier]:
            raise SaveConflictError(f"Persisted output changed after partial save: {identifier}")
    for identifier, text in validated.live_text:
        if live[identifier].ExportToString() != text:
            raise SaveConflictError(f"Live layer changed after partial save: {identifier}")
    if _context_digest(validated.stage) != validated.context_digest:
        raise SaveConflictError("Stage composition changed during recovery")
    return _persist(validated, recovery.persisted, storage=backend)


def advance_baseline_for_persisted_layers(
    stage: Usd.Stage,
    baseline: AuthoringBaseline,
    identifiers: Iterable[str],
    *,
    storage: PersistenceBackend | None = None,
) -> AuthoringBaseline:
    """Checkpoint only explicitly saved layers after a native main-layer save.

    The disk image must match the current live layer. Other layers keep their
    original before-images, so their pending edits remain visible.

    Args:
        stage: Stage containing the saved layers.
        baseline: Previous checkpoint.
        identifiers: Exact identifiers saved by the native action.
        storage: Same backend used for baseline capture.

    Returns:
        Checkpoint advanced for named layers only.

    Raises:
        SaveConflictError: If storage differs or a named layer does not match its persisted image.
    """
    if storage is not None and baseline.storage is not None and storage is not baseline.storage:
        raise SaveConflictError("Storage backend differs from baseline capture")
    backend = _storage(storage or baseline.storage)
    texts = dict(baseline.layer_text)
    revisions = dict(baseline.disk_digests)
    used = _save_layers(stage, baseline)
    for identifier in identifiers:
        layer = used.get(identifier)
        if layer is None or not (layer.realPath or "://" in layer.identifier):
            raise SaveConflictError(f"Layer is not a persisted stage layer: {identifier}")
        bytes_on_storage = backend.read_bytes(layer)
        disk_text = _decode_layer_image(_persisted_location(layer), bytes_on_storage)
        if disk_text != layer.ExportToString():
            raise SaveConflictError(f"Live layer differs from persisted image: {identifier}")
        texts[identifier] = disk_text
        revisions[identifier] = _digest(bytes_on_storage)
    return AuthoringBaseline(
        tuple(sorted(texts.items())),
        tuple(sorted(revisions.items())),
        tuple(sorted(str(path) for path in stage.GetLoadSet())),
        tuple(sorted(stage.GetMutedLayers())),
        backend,
        _carry_verified_clean_tokens(stage, baseline, texts),
    )
