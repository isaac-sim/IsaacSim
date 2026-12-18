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

"""Plan and transactionally transfer one exact USD property opinion."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

from isaacsim.asset.transformer.authoring.edit_transaction import (
    EditConflictError,
    _context_digest,
    _digest,
    _get_layer,
    _one_target,
    _restore_checked,
)
from isaacsim.asset.transformer.authoring.inspection import _valid_prim
from pxr import Sdf, Usd

__all__ = [
    "OpinionTransferPlan",
    "TransferUndo",
    "commit_opinion_transfer",
    "plan_opinion_transfer",
]


@dataclass(frozen=True, slots=True)
class OpinionTransferPlan:
    """Read-only move or copy preview with exact source and mapped destination."""

    composed_prim_path: str
    property_name: str
    source_layer_identifier: str
    source_spec_path: str
    destination_layer_identifier: str
    destination_spec_path: str
    mode: str
    destination_conflict: bool
    overwrite_existing: bool
    source_layer_digest: str
    destination_layer_digest: str
    context_digest: str
    mapped_path_lists: tuple[tuple[str, tuple[str, ...], tuple[str, ...]], ...]


@dataclass(frozen=True, slots=True)
class TransferUndo:
    """Guarded snapshots for a transfer, including newly created ancestors."""

    source_identifier: str
    destination_identifier: str
    source_before: str
    source_after: str
    destination_before: str
    destination_after: str

    def undo(self, *, can_edit: Callable[[Sdf.Layer], bool] | None = None) -> None:
        """Restore both complete before-images when neither layer has changed.

        Args:
            can_edit: Optional host policy for both touched layers.
        """
        self._restore(
            self.source_after,
            self.destination_after,
            self.source_before,
            self.destination_before,
            can_edit,
        )

    def redo(self, *, can_edit: Callable[[Sdf.Layer], bool] | None = None) -> None:
        """Reapply the committed images when neither layer has changed.

        Args:
            can_edit: Optional host policy for both touched layers.
        """
        self._restore(
            self.source_before,
            self.destination_before,
            self.source_after,
            self.destination_after,
            can_edit,
        )

    def _restore(
        self,
        expected_source: str,
        expected_destination: str,
        next_source: str,
        next_destination: str,
        can_edit: Callable[[Sdf.Layer], bool] | None,
    ) -> None:
        source = Sdf.Layer.Find(self.source_identifier)
        destination = Sdf.Layer.Find(self.destination_identifier)
        if source is None or destination is None:
            raise EditConflictError("Transfer layer is unavailable")
        for layer, expected in (
            (source, expected_source),
            (destination, expected_destination),
        ):
            if layer.ExportToString() != expected or not layer.permissionToEdit or (can_edit and not can_edit(layer)):
                raise EditConflictError("Layer changed or is protected; transfer undo needs review")
        if source is destination:
            _restore_checked(source, self.source_identifier, expected_source, next_source, can_edit)
            return
        try:
            _restore_checked(
                destination,
                self.destination_identifier,
                expected_destination,
                next_destination,
                can_edit,
            )
            _restore_checked(source, self.source_identifier, expected_source, next_source, can_edit)
        except Exception:
            destination.ImportFromString(expected_destination)
            source.ImportFromString(expected_source)
            raise


def _property_spec(layer: Sdf.Layer, path: Sdf.Path) -> Sdf.PropertySpec | None:
    return layer.GetPropertyAtPath(path)


def _check_permission(layer: Sdf.Layer, can_edit: Callable[[Sdf.Layer], bool] | None) -> None:
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError(f"Layer is not editable: {layer.identifier}")


def _map_path(path: Sdf.Path, source_target: Usd.EditTarget, destination_target: Usd.EditTarget) -> Sdf.Path:
    if not path.IsAbsolutePath():
        raise EditConflictError(f"Relative target path remapping is unsupported: {path}")
    composed = source_target.GetMapFunction().MapSourceToTarget(path.StripAllVariantSelections())
    if composed.isEmpty:
        raise EditConflictError(f"Source path cannot map to the selected occurrence: {path}")
    mapped = destination_target.MapToSpecPath(composed)
    if mapped.isEmpty or not mapped.IsAbsolutePath():
        raise EditConflictError(f"Path cannot map into destination: {path}")
    return mapped.StripAllVariantSelections()


def _relative_asset_is_safe(value: object, source: Sdf.Layer, destination: Sdf.Layer) -> bool:
    if isinstance(value, Sdf.AssetPath):
        asset = value.path
        if asset and not Path(asset).is_absolute() and "://" not in asset:
            return source.realPath != "" and Path(source.realPath).parent == Path(destination.realPath).parent
    if isinstance(value, dict):
        return all(_relative_asset_is_safe(item, source, destination) for item in value.values())
    if isinstance(value, Iterable) and not isinstance(value, (str, bytes, Sdf.Path)):
        return all(_relative_asset_is_safe(item, source, destination) for item in value)
    return True


def _contains_path(value: object) -> bool:
    if isinstance(value, (Sdf.Path, Sdf.PathListOp)):
        return True
    if isinstance(value, dict):
        return any(_contains_path(item) for item in value.values())
    if isinstance(value, Iterable) and not isinstance(value, (str, bytes, Sdf.AssetPath)):
        return any(_contains_path(item) for item in value)
    return False


def _verify_copy(
    source_spec: Sdf.PropertySpec,
    copied_spec: Sdf.PropertySpec,
    path_lists: tuple[tuple[str, tuple[str, ...], tuple[str, ...]], ...],
) -> None:
    if type(source_spec) is not type(copied_spec) or set(source_spec.ListInfoKeys()) != set(copied_spec.ListInfoKeys()):
        raise EditConflictError("Copied opinion fields differ from the source")
    for field in source_spec.ListInfoKeys():
        source_value = source_spec.GetInfo(field)
        copied_value = copied_spec.GetInfo(field)
        if field in {"targetPaths", "connectionPaths"}:
            for mode in (
                "explicit",
                "added",
                "prepended",
                "appended",
                "deleted",
                "ordered",
            ):
                expected = next(
                    (mapped for name, old, mapped in path_lists if name == field and old[0] == mode),
                    tuple(str(path) for path in getattr(source_value, f"{mode}Items")),
                )
                actual = tuple(str(path) for path in getattr(copied_value, f"{mode}Items"))
                if actual != expected:
                    raise EditConflictError("Copied path list did not verify")
            if copied_value.isExplicit != source_value.isExplicit:
                raise EditConflictError("Copied list-operation mode changed")
        elif copied_value != source_value:
            raise EditConflictError(f"Copied field did not verify: {field}")


def _mapped_lists(
    source: Sdf.Layer,
    source_path: Sdf.Path,
    source_target: Usd.EditTarget,
    destination_target: Usd.EditTarget,
    destination: Sdf.Layer,
) -> tuple[tuple[str, tuple[str, ...], tuple[str, ...]], ...]:
    result: list[tuple[str, tuple[str, ...], tuple[str, ...]]] = []
    path_fields = {"targetPaths", "connectionPaths"}
    spec = source.GetPropertyAtPath(source_path)
    if spec is None:
        raise EditConflictError("Source opinion disappeared")
    for field in spec.ListInfoKeys():
        value = spec.GetInfo(field)
        if not _relative_asset_is_safe(value, source, destination):
            raise EditConflictError("Relative asset path would change meaning in destination layer")
        if field in path_fields:
            if not isinstance(value, Sdf.PathListOp):
                raise EditConflictError(f"Unsupported path-list field: {field}")
            for mode in (
                "explicit",
                "added",
                "prepended",
                "appended",
                "deleted",
                "ordered",
            ):
                paths = getattr(value, f"{mode}Items")
                if paths:
                    mapped = tuple(str(_map_path(p, source_target, destination_target)) for p in paths)
                    result.append((field, (mode, *tuple(str(p) for p in paths)), mapped))
        elif _contains_path(value):
            raise EditConflictError(f"Unsupported path-valued metadata field: {field}")
    return tuple(result)


def _review_transfer_sites(
    prim: Usd.Prim,
    property_name: str,
    source: Sdf.Layer,
    destination: Sdf.Layer,
    source_spec_prim_path: str | None,
    destination_spec_prim_path: str | None,
    mode: str,
    can_edit: Callable[[Sdf.Layer], bool] | None,
) -> tuple[Sdf.Path, Sdf.Path, bool, tuple[tuple[str, tuple[str, ...], tuple[str, ...]], ...]]:
    """Recheck mapped sites, permissions, conflicts, and path lists without snapshots.

    Args:
        prim: Selected composed occurrence.
        property_name: Exact authored property to transfer.
        source: Layer containing the authored source opinion.
        destination: Layer proposed to receive the opinion.
        source_spec_prim_path: Explicit source site when mapping is ambiguous.
        destination_spec_prim_path: Explicit destination site when mapping is ambiguous.
        mode: Move or copy operation.
        can_edit: Optional host policy for touched layers.

    Returns:
        Mapped source and destination, conflict state, and remapped path lists.

    Raises:
        ValueError: If ``mode`` is not ``"move"`` or ``"copy"``.
        EditConflictError: If the opinion cannot be mapped or transferred with the current permissions.
    """
    if mode not in {"move", "copy"}:
        raise ValueError("Mode must be 'move' or 'copy'")
    if not prim.GetProperty(property_name):
        raise EditConflictError(f"Property does not exist: {prim.GetPath()}.{property_name}")
    _check_permission(destination, can_edit)
    if mode == "move":
        _check_permission(source, can_edit)
    source_node, source_prim = _one_target(prim, source, source_spec_prim_path)
    destination_node, destination_prim = _one_target(prim, destination, destination_spec_prim_path)
    source_path = source_prim.AppendProperty(property_name)
    destination_path = destination_prim.AppendProperty(property_name)
    spec = _property_spec(source, source_path)
    if spec is None:
        raise EditConflictError(f"No source opinion exists: {source_path}")
    conflict = _property_spec(destination, destination_path) is not None
    if source is destination and source_path == destination_path:
        raise EditConflictError("Source and destination are the same opinion")
    path_lists = _mapped_lists(
        source,
        source_path,
        Usd.EditTarget(source, source_node),
        Usd.EditTarget(destination, destination_node),
        destination,
    )
    return source_path, destination_path, conflict, path_lists


def plan_opinion_transfer(
    stage: Usd.Stage,
    composed_prim_path: str,
    property_name: str,
    source_layer_identifier: str,
    destination_layer_identifier: str,
    *,
    source_spec_prim_path: str | None = None,
    destination_spec_prim_path: str | None = None,
    mode: str = "move",
    overwrite_existing: bool = False,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> OpinionTransferPlan:
    """Preview exact paths and destination conflicts without mutating either layer.

    Args:
        stage: Stage containing the selected occurrence.
        composed_prim_path: Selected prim in composed namespace.
        property_name: Property whose exact authored spec is transferred.
        source_layer_identifier: Layer containing the authored source opinion.
        destination_layer_identifier: Layer proposed to receive the opinion.
        source_spec_prim_path: Explicit source site when composition is ambiguous.
        destination_spec_prim_path: Explicit destination site when ambiguous.
        mode: Move or copy operation.
        overwrite_existing: Explicit consent to replace an existing destination property spec.
        can_edit: Optional host policy for touched layers.

    Returns:
        Frozen source, mapped destination, conflict and path-list preview.
    """
    prim = _valid_prim(stage, composed_prim_path)
    source = _get_layer(stage, source_layer_identifier)
    destination = _get_layer(stage, destination_layer_identifier)
    source_path, destination_path, conflict, path_lists = _review_transfer_sites(
        prim,
        property_name,
        source,
        destination,
        source_spec_prim_path,
        destination_spec_prim_path,
        mode,
        can_edit,
    )
    source_text = source.ExportToString()
    destination_text = source_text if source is destination else destination.ExportToString()
    return OpinionTransferPlan(
        str(prim.GetPath()),
        property_name,
        source.identifier,
        str(source_path),
        destination.identifier,
        str(destination_path),
        mode,
        conflict,
        overwrite_existing,
        _digest(source_text),
        _digest(destination_text),
        _context_digest(stage),
        path_lists,
    )


def commit_opinion_transfer(
    stage: Usd.Stage,
    plan: OpinionTransferPlan,
    *,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> TransferUndo:
    """Copy, verify, then optionally remove an opinion; roll back on failure.

    Args:
        stage: Stage containing the reviewed composition occurrence.
        plan: Frozen transfer preview to commit.
        can_edit: Optional host policy rechecked before mutation.

    Returns:
        Guarded undo and redo snapshots for both touched layers.

    Raises:
        EditConflictError: If the reviewed context changes or the opinion cannot be copied safely.
    """
    source = _get_layer(stage, plan.source_layer_identifier)
    destination = _get_layer(stage, plan.destination_layer_identifier)
    source_before = source.ExportToString()
    destination_before = source_before if source is destination else destination.ExportToString()
    source_digest = _digest(source_before)
    destination_digest = _digest(destination_before)
    if source_digest != plan.source_layer_digest or destination_digest != plan.destination_layer_digest:
        raise EditConflictError("Transfer context changed since preview")
    prim = _valid_prim(stage, plan.composed_prim_path)
    source_path, destination_path, conflict, path_lists = _review_transfer_sites(
        prim,
        plan.property_name,
        source,
        destination,
        str(Sdf.Path(plan.source_spec_path).GetParentPath()),
        str(Sdf.Path(plan.destination_spec_path).GetParentPath()),
        plan.mode,
        can_edit,
    )
    refreshed = OpinionTransferPlan(
        str(prim.GetPath()),
        plan.property_name,
        source.identifier,
        str(source_path),
        destination.identifier,
        str(destination_path),
        plan.mode,
        conflict,
        plan.overwrite_existing,
        source_digest,
        destination_digest,
        plan.context_digest,
        path_lists,
    )
    if refreshed != plan:
        raise EditConflictError("Transfer mapping changed since preview")
    if _context_digest(stage) != plan.context_digest:
        raise EditConflictError("Transfer context changed since preview")
    if plan.destination_conflict and not plan.overwrite_existing:
        raise EditConflictError(f"Destination opinion already exists: {plan.destination_spec_path}")
    source_path = Sdf.Path(plan.source_spec_path)
    destination_path = Sdf.Path(plan.destination_spec_path)
    try:
        with Sdf.ChangeBlock():
            if destination.GetPrimAtPath(destination_path.GetParentPath()) is None:
                if Sdf.CreatePrimInLayer(destination, destination_path.GetParentPath()) is None:
                    raise EditConflictError("Could not create destination ancestor")
            if plan.destination_conflict:
                destination_parent = destination.GetPrimAtPath(destination_path.GetParentPath())
                destination_spec = destination.GetPropertyAtPath(destination_path)
                if destination_parent is None or destination_spec is None:
                    raise EditConflictError("Destination opinion disappeared before override")
                destination_parent.RemoveProperty(destination_spec)
                if destination.GetPropertyAtPath(destination_path) is not None:
                    raise EditConflictError("Could not remove destination opinion before override")
            if not Sdf.CopySpec(source, source_path, destination, destination_path):
                raise EditConflictError("Could not copy source opinion")
            for field, old_items, new_items in plan.mapped_path_lists:
                copied_spec = destination.GetPropertyAtPath(destination_path)
                operation = copied_spec.targetPathList if field == "targetPaths" else copied_spec.connectionPathList
                setattr(
                    operation,
                    f"{old_items[0]}Items",
                    [Sdf.Path(path) for path in new_items],
                )
            copied = destination.GetPropertyAtPath(destination_path)
            if copied is None:
                raise EditConflictError("Copied opinion did not verify at destination")
            _verify_copy(source.GetPropertyAtPath(source_path), copied, plan.mapped_path_lists)
            if plan.mode == "move":
                source.GetPrimAtPath(source_path.GetParentPath()).RemoveProperty(source.GetPropertyAtPath(source_path))
                if source.GetPropertyAtPath(source_path) is not None:
                    raise EditConflictError("Could not remove source opinion")
    except Exception:
        destination.ImportFromString(destination_before)
        if source is not destination:
            source.ImportFromString(source_before)
        raise
    return TransferUndo(
        source.identifier,
        destination.identifier,
        source_before,
        source.ExportToString(),
        destination_before,
        destination.ExportToString(),
    )
