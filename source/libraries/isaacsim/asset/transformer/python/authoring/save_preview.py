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

"""Read-only exact local field previews for reviewed selective Save."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass

from isaacsim.asset.transformer.authoring.destination_discovery import DestinationSite, discover_destination_sites
from isaacsim.asset.transformer.authoring.structure import AssetStructure, AssetStructureDetector, Eligibility
from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    SavePlan,
    _attribute_spec_text,
    _clear_source_field,
    _clone,
    _copy_selected_field,
    _destination_attribute_data_changed,
    _ensure_schema_token,
    _fields_at_path,
    _list_op_text,
    _overlaid_field_value,
    _save_layers,
    _save_target,
)
from pxr import Sdf, Usd

__all__ = ["SaveFieldPreview", "SavePreviewContext", "preview_targeted_save_plan"]

_ABSENT = "(no local opinion)"
_PENDING = "(requires Save validation)"


@dataclass(frozen=True, slots=True)
class SaveFieldPreview:
    """Before/current/proposed text of one exact local opinion field."""

    source_baseline_text: str
    source_current_text: str
    source_proposed_text: str
    destination_baseline_text: str
    destination_current_text: str
    destination_proposed_text: str
    destination_layer_identifier: str
    destination_spec_path: str
    status: str
    reason: str
    primary_before_text: str = ""
    primary_after_text: str = ""
    primary_default_changed: bool = False
    destination_primary_current_text: str = ""
    destination_primary_proposed_text: str = ""
    destination_primary_default_changed: bool = False
    destination_data_changed: bool | None = None


def _field_text(layer: Sdf.Layer | None, path: str, field: str) -> str:
    """Format one exact local Sdf field for display.

    Args:
        layer: Live or before-image layer.
        path: Exact property spec path in that layer.
        field: Selected Sdf field key.

    Returns:
        Display text or an explicit absence marker.
    """
    if layer is None or not path:
        return _ABSENT
    if field == "attributeSpec":
        return _attribute_spec_text(layer, path) or _ABSENT
    spec = layer.GetObjectAtPath(Sdf.Path(path))
    if field == "primDefinition":
        return repr(spec.typeName) if isinstance(spec, Sdf.PrimSpec) and spec.typeName else _ABSENT
    if spec is None or not spec.HasInfo(field):
        return _ABSENT
    value = spec.GetInfo(field)
    return _list_op_text(value) if isinstance(value, Sdf.TokenListOp) else repr(value)


def _proposed_attribute_text(
    source: Sdf.Layer, source_path: str, destination: Sdf.Layer | None, destination_path: str
) -> str:
    """Preview the exact overlay of one authored attribute field map.

    Args:
        source: Live source layer containing the reviewed attribute.
        source_path: Exact source attribute path.
        destination: Current destination layer, if available.
        destination_path: Exact destination attribute path.

    Returns:
        Authored destination field map text after the reviewed overlay.
    """
    fields = _fields_at_path(destination, destination_path) if destination is not None else {}
    fields = dict(fields)
    source_fields = _fields_at_path(source, source_path)
    source_spec = source.GetAttributeAtPath(source_path)
    destination_spec = destination.GetAttributeAtPath(destination_path) if destination is not None else None
    for field, value_text in source_fields.items():
        fields[field] = (
            repr(_overlaid_field_value(source_spec, destination_spec, field))
            if field in {"customData", "assetInfo"}
            else value_text
        )
    return repr(tuple(sorted(fields.items())))


def _default_text(layer: Sdf.Layer | None, path: str) -> str:
    """Get one authored default for compact value summaries.

    Args:
        layer: Source baseline or current layer.
        path: Exact attribute path.

    Returns:
        Authored default text or the absence marker.
    """
    return _field_text(layer, path, "default")


class SavePreviewContext:
    """Reuse read-only layer snapshots and mappings for one review action.

    Construct a fresh context after any stage or baseline edit. Selection and
    destination choices may vary between calls within one action. The cached
    data is only a display snapshot; Save validation performs
    its own revision and permission checks.

    Args:
        stage: Stage currently shown in the review UI.
        baseline: Persisted before-images for this Save review.
    """

    def __init__(self, stage: Usd.Stage, baseline: AuthoringBaseline) -> None:
        self.stage = stage
        self.baseline = baseline
        self.used = _save_layers(stage, baseline)
        self.snapshots = dict(baseline.layer_text)
        self._baseline_layers: dict[str, Sdf.Layer] = {}
        self._structures = {}
        self._sites = {}
        self._declarations_cache = {}
        self._mappings = {}

    def baseline_layer(self, identifier: str) -> Sdf.Layer | None:
        """Return a lazily parsed baseline layer, shared within this action.

        Args:
            identifier: Exact layer identifier.

        Returns:
            Parsed before-image, or None when no baseline is available.
        """
        if identifier not in self.snapshots:
            return None
        if identifier not in self._baseline_layers:
            self._baseline_layers[identifier] = _clone(self.snapshots[identifier])
        return self._baseline_layers[identifier]

    def structure(self, prim_path: str) -> AssetStructure:
        """Inspect one composed occurrence at most once per action.

        Args:
            prim_path: Composed occurrence path.

        Returns:
            Structure eligibility and source information.
        """
        if prim_path not in self._structures:
            self._structures[prim_path] = AssetStructureDetector().inspect(self.stage, prim_path)
        return self._structures[prim_path]

    def sites(self, prim_path: str, source_identifier: str) -> tuple[DestinationSite, ...]:
        """Discover mapped prim sites once, independent of property name.

        Args:
            prim_path: Composed occurrence path.
            source_identifier: Exact source layer identifier.

        Returns:
            Destination rows with exact mapped prim paths.
        """
        key = (prim_path, source_identifier)
        if key not in self._sites:
            self._sites[key] = discover_destination_sites(
                self.stage,
                prim_path,
                source_layer_identifier=source_identifier,
                include_impact_paths=False,
                _declarations_cache=self._declarations_cache,
            )
        return self._sites[key]

    def mapping(self, prim_path: str, destination_identifier: str) -> tuple[object, Sdf.Path]:
        """Map a composed prim into one active destination once.

        Args:
            prim_path: Composed occurrence path.
            destination_identifier: Exact destination layer identifier.

        Returns:
            Mapped source node and destination prim path.
        """
        key = (prim_path, destination_identifier)
        if key not in self._mappings:
            prim = self.stage.GetPrimAtPath(prim_path)
            self._mappings[key] = _save_target(prim, self.used[destination_identifier])
        return self._mappings[key]

    def preview(
        self,
        plan: SavePlan,
        *,
        selected_plans: Iterable[SavePlan] | None = None,
        overrides: dict[str, str] | None = None,
    ) -> SaveFieldPreview:
        """Preview one plan using shared operation-scoped snapshots.

        Args:
            plan: One reviewed field plan.
            selected_plans: Full selected set for overlap diagnostics.
            overrides: Final proposed destination choices for that set.

        Returns:
            Read-only local source and destination preview.
        """
        return _preview_targeted_save_plan(self, plan, selected_plans=selected_plans, overrides=overrides)


def preview_targeted_save_plan(
    stage: Usd.Stage,
    baseline: AuthoringBaseline,
    plan: SavePlan,
    *,
    selected_plans: Iterable[SavePlan] | None = None,
    overrides: dict[str, str] | None = None,
) -> SaveFieldPreview:
    """Preview one field using a fresh, operation-scoped context.

    Args:
        stage: Explicit stage being reviewed.
        baseline: Persisted before-images.
        plan: One routed field plan.
        selected_plans: Optional full selected set for overlap diagnostics.
        overrides: Proposed delta-ID to destination-layer choices.

    Returns:
        Read-only field preview and mapping diagnostic.
    """
    return SavePreviewContext(stage, baseline).preview(plan, selected_plans=selected_plans, overrides=overrides)


def _preview_targeted_save_plan(
    context: SavePreviewContext,
    plan: SavePlan,
    *,
    selected_plans: Iterable[SavePlan] | None = None,
    overrides: dict[str, str] | None = None,
) -> SaveFieldPreview:
    """Preview exact local source and destination fields without storage I/O.

    An attribute default is copied to the destination and cleared from a
    distinct source. Relationship list operations and overlapping selected
    plans need complete Save validation before their composed result is known.
    This display snapshot does not replace the permission, revision, route,
    conflict, and output validation performed before commit. Caller must be
    outside an open ``Sdf.ChangeBlock``. Text is not edit serialization.

    Args:
        context: Operation-scoped read-only stage and baseline snapshots.
        plan: One routed field plan.
        selected_plans: Optional full selected set for overlap diagnostics.
        overrides: Reviewed delta-ID to destination-layer choices.

    Returns:
        Read-only field preview and mapping diagnostic.
    """
    stage = context.stage
    used = context.used
    source_id = plan.delta.layer_identifier
    source_path = plan.delta.spec_path
    source_current = _field_text(used.get(source_id), source_path, plan.delta.field)
    source_baseline = plan.delta.before_text if plan.delta.before_text is not None else _ABSENT
    if overrides:
        overrides = {
            key: layer.identifier if (layer := Sdf.Layer.Find(identifier)) is not None else identifier
            for key, identifier in overrides.items()
        }
    destination_id = (overrides or {}).get(plan.delta.id, plan.target_layer_identifier)
    destination_path = plan.target_spec_path
    status = plan.status
    reason = plan.reason
    if destination_id != plan.target_layer_identifier:
        layer = used.get(destination_id)
        prim = stage.GetPrimAtPath(plan.composed_prim_path)
        if layer is None or not prim or not prim.IsValid():
            status, reason, destination_path = "unresolved", "Override destination is not composed", ""
        else:
            try:
                _, mapped = context.mapping(plan.composed_prim_path, destination_id)
                destination_path = str(mapped.AppendProperty(plan.property_name) if plan.property_name else mapped)
            except (RuntimeError, ValueError) as exc:
                status, reason, destination_path = "unresolved", str(exc), ""
    if status == "ready" and destination_id != plan.target_layer_identifier:
        structure = context.structure(plan.composed_prim_path)
        if structure.status != Eligibility.ELIGIBLE:
            status, reason = "incompatible", structure.reason
        else:
            site = next(
                (
                    row
                    for row in context.sites(plan.composed_prim_path, structure.source_layer_identifier)
                    if row.layer_identifier == destination_id
                ),
                None,
            )
            expected_path = (
                str(Sdf.Path(site.spec_prim_path).AppendProperty(plan.property_name))
                if site and site.spec_prim_path and plan.property_name
                else site.spec_prim_path if site else ""
            )
            if site is None or site.state not in {"active", "empty"} or expected_path != destination_path:
                status, reason = "incompatible", "Destination has no unique active mapping for this property"
    destination_current = _field_text(used.get(destination_id), destination_path, plan.delta.field)
    destination_before_layer = context.baseline_layer(destination_id) if destination_path else None
    destination_baseline = _field_text(destination_before_layer, destination_path, plan.delta.field)
    same_field = source_id == destination_id and source_path == destination_path
    source_proposed = source_current if same_field or status != "ready" else _ABSENT
    proposed = _PENDING
    if status == "ready" and plan.delta.field != "targetPaths":
        proposed = source_current
        if plan.delta.field == "apiSchemas" and plan.delta.operation.startswith("delete:"):
            destination_layer = used.get(destination_id)
            source_layer = used.get(source_id)
            if destination_layer is not None and source_layer is not None:
                image = _clone(destination_layer.ExportToString())
                _copy_selected_field(stage, plan, source_layer, image)
                proposed = _field_text(image, destination_path, "apiSchemas")
                if not same_field:
                    source_image = _clone(source_layer.ExportToString())
                    _clear_source_field(source_image, plan)
                    source_proposed = _field_text(source_image, source_path, "apiSchemas")
        if plan.delta.field == "apiSchemas" and plan.delta.operation.startswith("apply:"):
            destination_layer = used.get(destination_id)
            image = (
                _clone(destination_layer.ExportToString())
                if destination_layer is not None
                else Sdf.Layer.CreateAnonymous()
            )
            _ensure_schema_token(image, destination_path, plan.delta.operation.removeprefix("apply:"))
            proposed = _field_text(image, destination_path, "apiSchemas")
            if not same_field and used.get(source_id) is not None:
                source_image = _clone(used[source_id].ExportToString())
                _clear_source_field(source_image, plan)
                source_proposed = _field_text(source_image, source_path, "apiSchemas")
        if plan.delta.field == "attributeSpec" and not same_field and used.get(source_id) is not None:
            proposed = _proposed_attribute_text(
                used[source_id], source_path, used.get(destination_id), destination_path
            )
        if plan.delta.field in {"customData", "assetInfo"} and not same_field:
            source_layer = used.get(source_id)
            source_spec = source_layer.GetObjectAtPath(source_path) if source_layer is not None else None
            destination_layer = used.get(destination_id)
            destination_spec = (
                destination_layer.GetObjectAtPath(destination_path) if destination_layer is not None else None
            )
            if source_spec is not None and source_spec.HasInfo(plan.delta.field):
                proposed = repr(_overlaid_field_value(source_spec, destination_spec, plan.delta.field))
    elif status == "ready":
        reason = "Relationship list operations require complete Save validation"
    overlapping = False
    if selected_plans is not None and status == "ready":
        overlapping = any(
            other.delta.id != plan.delta.id
            and (overrides or {}).get(other.delta.id, other.target_layer_identifier) == destination_id
            and other.composed_prim_path == plan.composed_prim_path
            and other.property_name == plan.property_name
            and other.delta.field == plan.delta.field
            for other in selected_plans
        )
        if overlapping:
            proposed = _PENDING
            reason = "Multiple selected fields share this destination; validate the complete set"
    primary_before = plan.delta.primary_before_text or _ABSENT if plan.delta.field == "attributeSpec" else ""
    primary_after = plan.delta.primary_after_text or _ABSENT if plan.delta.field == "attributeSpec" else ""
    destination_primary_current = (
        _default_text(used.get(destination_id), destination_path) if plan.delta.field == "attributeSpec" else ""
    )
    source_has_default = (
        plan.delta.field == "attributeSpec"
        and used.get(source_id) is not None
        and used[source_id].GetAttributeAtPath(source_path) is not None
        and used[source_id].GetAttributeAtPath(source_path).HasInfo("default")
    )
    destination_primary_proposed = primary_after if source_has_default else destination_primary_current
    destination_data_changed = (
        _destination_attribute_data_changed(
            used.get(source_id), source_path, used.get(destination_id), destination_path, destination_before_layer
        )
        if status == "ready" and not overlapping and plan.delta.field == "attributeSpec"
        else None
    )
    return SaveFieldPreview(
        source_baseline,
        source_current,
        source_proposed,
        destination_baseline,
        destination_current,
        proposed,
        destination_id,
        destination_path,
        status,
        reason,
        primary_before,
        primary_after,
        bool(plan.delta.field == "attributeSpec" and primary_before != primary_after),
        destination_primary_current,
        destination_primary_proposed,
        bool(plan.delta.field == "attributeSpec" and destination_primary_current != destination_primary_proposed),
        destination_data_changed,
    )
