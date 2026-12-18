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

"""Session-only variant previews and explicit persisted variant selection."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

from isaacsim.asset.transformer.authoring.edit_transaction import (
    EditConflictError,
    EditUndo,
    _get_layer,
    _one_target,
)
from isaacsim.asset.transformer.authoring.inspection import _valid_prim
from pxr import Sdf, Usd

__all__ = ["VariantPreview", "persist_variant_selection"]


@dataclass(slots=True)
class VariantPreview:
    """Restore only the prior session variant field when the preview exits."""

    stage: Usd.Stage
    prim_path: str
    variant_set_name: str = "Physics"
    names: tuple[str, ...] = field(init=False)
    prior_selection: str | None = field(init=False)
    _session: Sdf.Layer = field(init=False, repr=False)
    _prior_opinion: str | None = field(init=False, repr=False)
    _expected_opinion: str | None = field(init=False, repr=False)
    _created_paths: tuple[Sdf.Path, ...] = field(init=False, repr=False)
    _active: bool = field(init=False, repr=False)

    def __post_init__(self) -> None:
        """Capture the prior session opinion and discover available choices.

        Raises:
            ValueError: If the configured variant set does not exist.
        """
        prim = _valid_prim(self.stage, self.prim_path)
        variant_set = prim.GetVariantSet(self.variant_set_name)
        if not variant_set.IsValid():
            raise ValueError(f"Variant set does not exist: {self.variant_set_name}")
        self.names = tuple(variant_set.GetVariantNames())
        self.prior_selection = variant_set.GetVariantSelection() or None
        self._session = self.stage.GetSessionLayer()
        self._prior_opinion = self._read_opinion()
        self._expected_opinion = self._prior_opinion
        self._created_paths = ()
        self._active = True

    def __enter__(self) -> VariantPreview:
        """Return the active preview context.

        Returns:
            This preview context.
        """
        return self

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        """Restore the prior session field while retaining unrelated edits.

        Args:
            exc_type: Exception type raised inside the context, if any.
            exc_value: Exception raised inside the context, if any.
            traceback: Traceback from the context exception, if any.
        """
        self.close()

    def _read_opinion(self) -> str | None:
        spec = self._session.GetPrimAtPath(self.prim_path)
        return spec.variantSelections.get(self.variant_set_name) if spec is not None else None

    def _write_opinion(self, name: str | None) -> None:
        layer = self._session
        spec = layer.GetPrimAtPath(self.prim_path)
        if spec is None and name is not None:
            path = Sdf.Path(self.prim_path)
            missing: list[Sdf.Path] = []
            while path != Sdf.Path.absoluteRootPath and layer.GetPrimAtPath(path) is None:
                missing.append(path)
                path = path.GetParentPath()
            spec = Sdf.CreatePrimInLayer(layer, self.prim_path)
            self._created_paths = tuple(missing) + self._created_paths
        if spec is not None:
            if name is None:
                if self.variant_set_name in spec.variantSelections:
                    del spec.variantSelections[self.variant_set_name]
            else:
                spec.variantSelections[self.variant_set_name] = name

    def _check(self, can_edit: Callable[[Sdf.Layer], bool] | None) -> None:
        if self._read_opinion() != self._expected_opinion:
            raise EditConflictError("Session variant opinion changed during preview")
        if not self._session.permissionToEdit or (can_edit is not None and not can_edit(self._session)):
            raise EditConflictError("Session layer is not editable")

    def preview(self, name: str | None, *, can_edit: Callable[[Sdf.Layer], bool] | None = None) -> None:
        """Choose a discovered variant in the session layer, or clear the preview.

        Args:
            name: Discovered variant name, or None to clear the session opinion.
            can_edit: Optional host policy for the session layer.

        Raises:
            ValueError: If ``name`` is not an available variant.
            EditConflictError: If the preview is closed or its session opinion cannot be edited safely.
        """
        if not self._active:
            raise EditConflictError("Variant preview is closed")
        if name is not None and name not in self.names:
            raise ValueError(f"Unknown variant name: {name}")
        self._check(can_edit)
        self._write_opinion(name)
        self._expected_opinion = name

    def close(self, *, can_edit: Callable[[Sdf.Layer], bool] | None = None) -> None:
        """Restore the prior field and prune only empty created ancestors.

        Args:
            can_edit: Optional host policy for the session layer.
        """
        if not self._active:
            return
        self._check(can_edit)
        self._write_opinion(self._prior_opinion)
        for path in self._created_paths:
            spec = self._session.GetPrimAtPath(path)
            if spec is None or len(spec.properties) or len(spec.nameChildren) or len(spec.variantSelections):
                continue
            if set(spec.ListInfoKeys()) - {"specifier"}:
                continue
            parent = self._session.GetPrimAtPath(path.GetParentPath())
            if parent is None:
                parent = self._session.pseudoRoot
            del parent.nameChildren[spec.name]
        self._active = False


def persist_variant_selection(
    stage: Usd.Stage,
    prim_path: str,
    variant_set_name: str,
    selection: str | None,
    layer_identifier: str,
    *,
    target_spec_prim_path: str | None = None,
    can_edit: Callable[[Sdf.Layer], bool] | None = None,
) -> EditUndo:
    """Author a named selection to one mapped layer and return guarded undo data.

    Args:
        stage: Stage containing the selected occurrence.
        prim_path: Composed prim receiving the variant selection.
        variant_set_name: Existing variant set to select.
        selection: Variant name, or None to clear the authored selection.
        layer_identifier: Exact destination layer identifier.
        target_spec_prim_path: Explicit mapped site when composition is ambiguous.
        can_edit: Optional host policy for the destination layer.

    Returns:
        Guarded layer undo and redo data.

    Raises:
        ValueError: If the variant set or requested selection does not exist.
        EditConflictError: If the destination cannot be mapped or edited safely.
    """
    prim = _valid_prim(stage, prim_path)
    variant_set = prim.GetVariantSet(variant_set_name)
    if not variant_set.IsValid():
        raise ValueError(f"Variant set does not exist: {variant_set_name}")
    if selection is not None and selection not in variant_set.GetVariantNames():
        raise ValueError(f"Unknown variant name: {selection}")
    layer = _get_layer(stage, layer_identifier)
    if not layer.permissionToEdit or (can_edit is not None and not can_edit(layer)):
        raise EditConflictError("Selection destination is not editable")
    _, mapped_prim = _one_target(prim, layer, target_spec_prim_path)
    before = layer.ExportToString()
    try:
        with Sdf.ChangeBlock():
            spec = layer.GetPrimAtPath(mapped_prim)
            if spec is None and selection is not None:
                spec = Sdf.CreatePrimInLayer(layer, mapped_prim)
            if spec is not None:
                if selection is None:
                    if variant_set_name in spec.variantSelections:
                        del spec.variantSelections[variant_set_name]
                else:
                    spec.variantSelections[variant_set_name] = selection
    except Exception:
        layer.ImportFromString(before)
        raise
    return EditUndo(layer.identifier, before, layer.ExportToString())
