# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Interactive Save coordinator and modal review for structured robot assets."""

from __future__ import annotations

import asyncio
import hashlib
import json
import os
import time
from collections.abc import Callable
from inspect import signature
from itertools import chain, islice
from pathlib import Path

import carb
import carb.input
import carb.settings
import omni.kit.actions.core
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.asset.transformer.authoring.destination_discovery import discover_destination_sites
from isaacsim.asset.transformer.authoring.inspection import inspect_prim
from isaacsim.asset.transformer.authoring.save_preview import (
    SaveFieldPreview,
    SavePreviewContext,
    preview_targeted_save_plan,
)
from isaacsim.asset.transformer.authoring.structure import (
    AssetStructureDetector,
    Eligibility,
)
from isaacsim.asset.transformer.authoring.targeted_save import (
    AuthoringBaseline,
    SaveConflictError,
    advance_baseline_for_persisted_layers,
    collect_authored_deltas,
    collect_authored_deltas_iter,
    commit_targeted_save,
    iter_targeted_save_plans,
    persist_live_layer_if_revision,
    retry_targeted_save,
    validate_targeted_save,
)
from isaacsim.asset.transformer.models import RuleProfile
from isaacsim.asset.transformer.ui.save_validation import SaveValidationSection, _load_validation_api
from isaacsim.gui.menu import register_save_handler
from omni.kit.window.filepicker import FilePickerDialog
from omni.ui import color as cl
from pxr import Sdf, Tf, Usd

from .constants import FOLDER_ICON_URL
from .persistence import AuthoringPersistenceBackend
from .property_labels import property_label, property_labels
from .save_settings import DEFAULT_SAVE_PROFILE_SETTING, DIRECT_LAYER_SAVE, SAVE_BEHAVIOR_SETTING
from .style import save_operation_color
from .ui_lifecycle import defer_window_destroy

__all__ = ["SaveCoordinator"]

_SURFACE = cl("#252527")
_PICKER_LIST = cl("#1B1C20")
_HEADER = cl("#1E1E20")
_TEXT = cl("#D4D4D8")
_MUTED = cl("#A1A1AA")
_DESTINATION = cl("#D4D4D8")
_SELECTED_ROW = cl("#3B3D40")
_ACCENT = cl("#72B4F3")


class _SaveTreeItem(ui.AbstractItem):
    """One prim branch or authored-field leaf in the Save review tree.

    Args:
        path: Full composed prim path.
        label: Visible branch or attribute label.
        plan: Reviewed authored unit for a leaf, or None for a branch.
    """

    def __init__(self, path: str, label: str, plan: object | None = None) -> None:
        super().__init__()
        self.path = path
        self.label = label
        self.plan = plan
        self.children: list[_SaveTreeItem] = []
        self.value_model = ui.SimpleStringModel(label)


class _SaveTreeModel(ui.AbstractItemModel):
    """Hierarchical composed prim paths with reviewed fields as leaves.

    Args:
        plans: Visible reviewed units.
        labels: Display labels keyed by authored delta identifier.
    """

    def __init__(self, plans: tuple[object, ...], labels: dict[str, str]) -> None:
        super().__init__()
        self.roots: list[_SaveTreeItem] = []
        self.branches: dict[str, _SaveTreeItem] = {}
        self.leaves: dict[str, _SaveTreeItem] = {}
        for plan in plans:
            parent = None
            components = [part for part in plan.composed_prim_path.split("/") if part]
            for depth, component in enumerate(components):
                path = "/" + "/".join(components[: depth + 1])
                branch = self.branches.get(path)
                if branch is None:
                    branch = _SaveTreeItem(path, component)
                    self.branches[path] = branch
                    (self.roots if parent is None else parent.children).append(branch)
                parent = branch
            leaf = _SaveTreeItem(plan.composed_prim_path, labels[plan.delta.id], plan)
            (self.roots if parent is None else parent.children).append(leaf)
            self.leaves[plan.delta.id] = leaf

    def get_item_children(self, item: _SaveTreeItem | None = None) -> list[_SaveTreeItem]:
        """Return native TreeView children for the requested branch.

        Args:
            item: Parent branch, or None for roots.

        Returns:
            Ordered child rows.
        """
        return self.roots if item is None else item.children

    def get_item_value_model_count(self, item: _SaveTreeItem | None) -> int:
        """Expose the four review columns.

        Args:
            item: Row queried by TreeView.

        Returns:
            Column count.
        """
        return 4

    def get_item_value_model(self, item: _SaveTreeItem | None, column_id: int) -> ui.AbstractValueModel | None:
        """Provide a stable display model for a tree cell.

        Args:
            item: Row queried by TreeView.
            column_id: Column index.

        Returns:
            Item label model, if present.
        """
        return None if item is None else item.value_model


class _SaveTreeDelegate(ui.AbstractItemDelegate):
    """Paint compact review columns while native TreeView owns selection.

    Args:
        coordinator: Owner of review state and row actions.
    """

    def __init__(self, coordinator: SaveCoordinator) -> None:
        super().__init__()
        self._coordinator = coordinator

    def build_branch(
        self,
        model: object,
        item: _SaveTreeItem | None = None,
        column_id: int = 0,
        level: int = 0,
        expanded: bool = False,
    ) -> None:
        """Leave Kit's clipped branch gutter empty; row content draws its icon.

        Args:
            model: Native item model.
            item: Branch or leaf.
            column_id: Column index.
            level: Tree depth.
            expanded: Native expansion state.
        """

    def build_header(self, column_id: int = 0) -> None:
        """Label the native resizable review columns.

        Args:
            column_id: Column index.
        """
        ui.Label(
            ("SAVE / ATTRIBUTE", "DELTA", "SAVE TO", "STATUS")[column_id],
            height=27,
            style={"color": _MUTED, "background_color": _HEADER},
        )

    def build_widget(
        self,
        model: object,
        item: _SaveTreeItem | None = None,
        index: int = 0,
        level: int = 0,
        expanded: bool = False,
    ) -> None:
        """Build one tree cell without rebuilding unrelated rows.

        Args:
            model: Native item model.
            item: Branch or leaf.
            index: Column index.
            level: Tree depth.
            expanded: Native expansion state.
        """
        if item is not None:
            self._coordinator._build_tree_cell(item, index)


def _built_in_profile_path() -> Path:
    """Locate the installed Isaac Sim Structure profile.

    Returns:
        Absolute JSON profile path in the rules extension.
    """
    manager = omni.kit.app.get_app().get_extension_manager()
    root = manager.get_extension_path_by_module("isaacsim.asset.transformer.rules")
    if not root:
        raise FileNotFoundError("Isaac Sim Structure rules extension is unavailable")
    return Path(root) / "data" / "isaacsim_structure.json"


def _built_in_profile() -> RuleProfile:
    """Load the default Asset Transformer profile.

    Returns:
        The built-in Isaac Sim Structure profile.
    """
    return RuleProfile.from_dict(json.loads(_built_in_profile_path().read_text()))


class SaveCoordinator:
    """Own the single interactive Save hook, baseline, and modal lifecycle."""

    def __init__(self) -> None:
        self._context = omni.usd.get_context()
        self._storage = AuthoringPersistenceBackend()
        self._validation_section = SaveValidationSection()
        self._post_save_task = None
        self._post_save_serial = 0
        self._finalizing_save = False
        self._alive = True
        self._stage = None
        self._baseline = None
        self._baseline_error = ""
        self._profile = None
        try:
            default_profile_path = str(_built_in_profile_path())
        except FileNotFoundError:
            default_profile_path = ""
        self._profile_path = ui.SimpleStringModel(default_profile_path)
        configured_profile = carb.settings.get_settings().get_as_string(DEFAULT_SAVE_PROFILE_SETTING).strip()
        self._configured_profile = configured_profile
        if configured_profile:
            self._profile_path.set_value(configured_profile)
        self._profile_path.add_end_edit_fn(lambda _model: self._profile_edit_finished())
        self._profile_picker = None
        self._show_needs_attention = ui.SimpleBoolModel(False)
        self._show_needs_attention.add_value_changed_fn(lambda _model: self._refresh_deferred_visibility())
        self._planned_profile_path = ""
        self._profile_fingerprint = ""
        self._all_plans = ()
        self._structures = {}
        self._dialog = None
        self._picker = None
        self._picker_sites = ()
        self._picker_plan = None
        self._picker_selected_identifier = None
        self._picker_highlights = {}
        self._picker_actions = ()
        self._picker_footer = None
        self._picker_status = ""
        self._bulk_task = None
        self._bulk_generation = 0
        self._destination_sites_cache = {}
        self._main_confirm = None
        self._plans = ()
        self._attention_revisions = {}
        self._attention_revision_errors = {}
        self._omitted_noops = set()
        self._override_omitted = set()
        self._field_previews = {}
        self._preview_errors = {}
        self._selection = {}
        self._selected_plan_id = ""
        self._show_needs_attention.set_value(False)
        self._detail_expanded = False
        self._rows_scroll_y = 0.0
        self._rows_scroll = None
        self._tree = None
        self._tree_model = None
        self._tree_delegate = _SaveTreeDelegate(self)
        self._tree_expansion_ready = False
        self._tree_highlights = {}
        self._tree_disclosure_verticals = {}
        self._detail_frame = None
        self._status_label = None
        self._collapsed_paths = set()
        self._overrides = {}
        self._validated = None
        self._status = ""
        self._recovery = None
        self._preparing = False
        self._planning_task = None
        self._planning_generation = 0
        self._notice = None
        self._stage_revision = 0
        self._yield_frame = omni.kit.app.get_app().next_update_async
        self._stage_events = self._context.get_stage_event_stream().create_subscription_to_pop(
            self._on_stage_event, name="isaacsim.asset.transformer.ui.save_baseline"
        )
        self._attach_stage()
        self._native_save = None
        self._save_before_transition = False
        self._release_save = register_save_handler(self._on_save, file_save_handler=self._on_file_save)

    def checkpoint_external_persist(self, identifiers: tuple[str, ...]) -> None:
        """Advance only files persisted by another authoring action.

        Args:
            identifiers: Exact persisted layer identifiers.
        """
        if self._stage is None or self._baseline is None:
            return
        if self._baseline.review_layer_text:
            self._baseline = AuthoringBaseline.capture_live(self._stage, storage=self._storage)
        else:
            self._baseline = advance_baseline_for_persisted_layers(
                self._stage, self._baseline, identifiers, storage=self._storage
            )

    def destroy(self) -> None:
        """Release Save ownership before tearing down the UI and stage context."""
        self._alive = False
        self._cancel_post_save()
        self._validation_section.destroy()
        self._native_save = None
        self._save_before_transition = False
        self._release_save()
        self._cancel_planning()
        self._stage_events = None
        self._notice = None
        self._close_picker()
        self._close_profile_picker()
        self._close_main_confirm()
        self._close_dialog()
        self._stage = None
        self._baseline = None

    def _on_stage_event(self, event: object) -> None:
        event_type = int(event.type)
        if event_type in (
            int(omni.usd.StageEventType.OPENED),
            int(omni.usd.StageEventType.CLOSED),
        ):
            self._attach_stage()
        elif event_type == int(getattr(omni.usd.StageEventType, "SAVED", -1)):
            self._checkpoint_native_save()

    def _checkpoint_native_save(self) -> None:
        """Advance only layers whose live image exactly matches a saved file."""
        stage = self._context.get_stage()
        if stage is None or stage is not self._stage or self._baseline is None:
            return
        if self._baseline.review_layer_text:
            self._baseline = AuthoringBaseline.capture_live(stage, storage=self._storage)
            return
        old_ids = dict(self._baseline.layer_text)
        if any(
            (layer.realPath or "://" in layer.identifier) and layer.identifier not in old_ids
            for layer in stage.GetUsedLayers()
        ):
            self._baseline = None
            self._baseline_error = (
                "A Save As changed layer identity. Reopen the stage before targeted Save "
                "so pending edits cannot be mistaken for a saved baseline."
            )
            return
        for layer in stage.GetUsedLayers():
            if not layer.realPath and "://" not in layer.identifier:
                continue
            try:
                self._baseline = advance_baseline_for_persisted_layers(
                    stage, self._baseline, (layer.identifier,), storage=self._storage
                )
            except SaveConflictError:
                # The file did not receive this layer's live changes.
                continue

    def _attach_stage(self) -> None:
        stage = self._context.get_stage()
        if stage is self._stage:
            return
        self._cancel_post_save()
        self._native_save = None
        self._save_before_transition = False
        self._cancel_planning()
        self._notice = None
        self._close_picker()
        self._close_profile_picker()
        self._close_main_confirm()
        self._close_dialog()
        self._stage = stage
        self._stage_revision += 1
        if stage is not None:
            self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_usd_notice, stage)
        self._baseline = None
        self._baseline_error = ""
        self._recovery = None
        self._all_plans = ()
        self._plans = ()
        self._attention_revisions = {}
        self._attention_revision_errors = {}
        self._omitted_noops = set()
        self._override_omitted = set()
        self._structures = {}
        self._destination_sites_cache = {}
        self._collapsed_paths.clear()
        if stage is not None:
            try:
                self._baseline = AuthoringBaseline.capture_live(stage, storage=self._storage)
            except Exception as exc:
                self._baseline_error = str(exc)
                carb.log_warn(f"Could not capture authoring baseline: {exc}")

    def _on_usd_notice(self, _notice: object, _sender: object) -> None:
        """Invalidate an in-flight review when live stage content changes.

        Args:
            _notice: USD objects-changed notice.
            _sender: Stage that emitted the notice.
        """
        if isinstance(_notice, Usd.Notice.ObjectsChanged):
            paths = tuple(chain(_notice.GetResyncedPaths(), _notice.GetChangedInfoOnlyPaths()))
            render_root = Sdf.Path("/Render/OmniverseKit/HydraTextures")
            if paths and all(
                path.IsPropertyPath()
                and path.HasPrefix(render_root)
                and path.name in {"camera", "orderedVars"}
                and (prim := self._stage.GetPrimAtPath(path.GetPrimPath()))
                and prim.GetTypeName() == "RenderProduct"
                and self._stage.GetRelationshipAtPath(path)
                for path in paths
            ):
                # Kit updates these viewport relationships after saved layers recompose.
                return
        self._stage_revision += 1
        if self._finalizing_save and self._post_save_task is not None:
            self._cancel_post_save()
            self._notify_validation("Stage changed during saved-asset validation. Save again before continuing.")
        self._destination_sites_cache = {}
        self._cancel_bulk("Stage changed; choose a destination again.")
        if self._preparing:
            self._native_save = None
            self._save_before_transition = False
            self._cancel_planning()
            self._status = "Stage changed during Save preparation. Press File Save again to refresh."
            self._close_dialog()

    def _cancel_planning(self) -> None:
        """Invalidate every pending planning continuation before closing a stage."""
        self._cancel_bulk()
        self._planning_generation += 1
        self._preparing = False
        task = self._planning_task
        self._planning_task = None
        if task is not None and not task.done():
            task.cancel()

    def _planning_active(self, stage: object, generation: int) -> bool:
        """Check whether an async phase still belongs to this visible review.

        Args:
            stage: Stage captured by the Save request.
            generation: Save request generation.

        Returns:
            Whether planning can proceed safely.
        """
        return bool(
            generation == self._planning_generation
            and stage is self._stage
            and stage is self._context.get_stage()
            and self._preparing
            and self._dialog is not None
            and self._dialog.visible
        )

    def _progress(self, message: str) -> None:
        """Update the visible progress state before the next Kit frame.

        Args:
            message: Human-readable current planning phase.
        """
        self._status = message
        if self._dialog is not None:
            self._dialog.frame.rebuild()

    def _on_file_save(self, native_save: Callable[..., None], awaiting_completion: bool) -> bool:
        """Retain Kit's continuation while the active stage is reviewed."""
        if self._finalizing_save or self._validation_section.browsing_report:
            return True
        if self._save_before_transition and self._dialog is not None and self._dialog.visible:
            self._dialog.focus()
            return True
        consumed = self._on_save()
        if consumed:
            self._native_save = native_save
            self._save_before_transition = awaiting_completion
        return consumed

    def _cancel_post_save(self) -> None:
        self._post_save_serial += 1
        task = self._post_save_task
        self._post_save_task = None
        self._finalizing_save = False
        if task is not None and not task.done():
            task.cancel()

    @staticmethod
    def _notify_validation(message: str) -> None:
        import omni.kit.notification_manager as notifications

        notifications.post_notification(message, duration=8)

    def _finish_file_save(self, *, fallback: bool = False) -> None:
        """Complete native writes, then optional persisted validation, then a pending transition."""
        native_save = self._native_save
        awaiting_transition = self._save_before_transition
        resume = fallback or awaiting_transition
        request = self._validation_section.snapshot()
        self._native_save = None
        self._save_before_transition = False
        if request is None:
            if resume and native_save is not None:
                native_save() if fallback else native_save(reviewed=True)
            elif fallback:
                omni.kit.actions.core.execute_action("omni.kit.window.file", "save")
            return
        if self._finalizing_save:
            return
        stage = self._stage
        self._post_save_serial += 1
        serial = self._post_save_serial
        self._finalizing_save = True

        async def after_save(result: bool, message: str) -> None:
            if not self._alive or stage is not self._context.get_stage() or serial != self._post_save_serial:
                return
            if not result:
                self._finalizing_save = False
                self._post_save_task = None
                return
            self._post_save_task = asyncio.current_task()
            revision = self._stage_revision
            progress_notification = None
            try:
                api = _load_validation_api()
                if api is None:
                    self._notify_validation(
                        "Asset saved. Enable SimReady Asset Validation to validate it; no report was written."
                    )
                    return
                asset_uri = stage.GetRootLayer().realPath or stage.GetRootLayer().identifier
                report_uri = request.report_uri or api.default_report_uri(asset_uri)
                if awaiting_transition:
                    import omni.kit.notification_manager as notifications

                    progress_notification = notifications.post_notification(
                        "Asset saved. Running SimReady validation before continuing...", hide_after_timeout=False
                    )
                outcome = await api.start_saved_asset_validation(
                    asset_uri,
                    request.profile_id,
                    request.version,
                    show_results=not awaiting_transition,
                    report_uri=report_uri,
                )
                if stage is not self._context.get_stage() or revision != self._stage_revision:
                    raise asyncio.CancelledError()
                if outcome.error:
                    self._notify_validation(f"Asset saved. SimReady validation did not complete: {outcome.error}")
                if outcome.report_error:
                    self._notify_validation(outcome.report_error)
                elif outcome.report_uri:
                    self._notify_validation(f"SimReady validation report saved to {outcome.report_uri}")
            except asyncio.CancelledError:
                if not self._alive or stage is not self._context.get_stage() or revision != self._stage_revision:
                    raise
                self._notify_validation("Asset saved. SimReady validation was cancelled; no new report was written.")
            except Exception as exc:
                self._notify_validation(f"Asset saved. SimReady validation could not start: {exc}")
            finally:
                if progress_notification is not None:
                    progress_notification.dismiss()
                if serial == self._post_save_serial:
                    self._post_save_task = None
                    self._finalizing_save = False

        if resume and native_save is not None:
            try:
                native_save(reviewed=not fallback, after_save=after_save)
            except Exception:
                self._finalizing_save = False
                raise
        else:
            # Ordinary reviewed saves intentionally retain unchecked edits. Their
            # selected-layer transaction is already complete; do not flush other layers.
            self._post_save_task = asyncio.ensure_future(after_save(True, ""))

    def _on_save(self) -> bool:
        """Claim Save with only a bounded synchronous eligibility gate.

        Returns:
            Whether the native Save action was consumed.
        """
        if self._finalizing_save or self._validation_section.browsing_report:
            return True
        if carb.settings.get_settings().get_as_string(SAVE_BEHAVIOR_SETTING) == DIRECT_LAYER_SAVE:
            self._native_save = None
            self._save_before_transition = False
            self._cancel_planning()
            self._close_dialog()
            return False
        self._attach_stage()
        if self._dialog is not None and self._dialog.visible:
            self._dialog.focus()
            return True
        configured_profile = carb.settings.get_settings().get_as_string(DEFAULT_SAVE_PROFILE_SETTING).strip()
        if configured_profile != self._configured_profile:
            self._profile_path.set_value(configured_profile or str(_built_in_profile_path()))
            self._configured_profile = configured_profile
        stage = self._stage
        if stage is None:
            return False
        prims = iter(stage.TraverseAll())
        prefetched = []
        exhausted = False
        for _ in range(4):
            try:
                prefetched.append(next(prims))
            except StopIteration:
                exhausted = True
                break
        if exhausted and not any(self._asset_candidate(prim) for prim in prefetched):
            return False
        self._validation_section.reset(stage.GetRootLayer().realPath or stage.GetRootLayer().identifier)
        self._cancel_planning()
        self._plans = ()
        self._attention_revisions = {}
        self._attention_revision_errors = {}
        self._omitted_noops = set()
        self._override_omitted = set()
        self._field_previews = {}
        self._preview_errors = {}
        self._structures = {}
        self._destination_sites_cache = {}
        self._selection = {}
        self._selected_plan_id = ""
        self._detail_expanded = False
        self._rows_scroll_y = 0.0
        self._overrides = {}
        self._validated = None
        self._preparing = True
        self._status = "Preparing Save: scanning asset occurrences..."
        self._open_dialog()
        generation = self._planning_generation
        self._planning_task = asyncio.ensure_future(
            self._prepare_save(stage, generation, prims, prefetched, AssetStructureDetector())
        )
        return True

    @staticmethod
    def _asset_candidate(prim: Usd.Prim) -> bool:
        """Select prims with authored composition arcs for structure inspection.

        Args:
            prim: Composed prim from stage traversal.

        Returns:
            Whether this prim may introduce an asset source layer.
        """
        return bool(prim.HasAuthoredReferences() or prim.HasAuthoredPayloads())

    async def _prepare_save(
        self,
        stage: object,
        generation: int,
        prims: object,
        prefetched: list,
        detector: AssetStructureDetector,
        delegate_fallback: bool = True,
    ) -> None:
        """Plan exact selected fields over renderable, cancelable Kit frames.

        Args:
            stage: Stage captured by the Save request.
            generation: Request generation used to reject stale continuations.
            prims: Remaining composed prim iterator after the bounded gate.
            prefetched: Prim handles read by the bounded synchronous gate.
            detector: Structure detector used for remaining occurrences.
            delegate_fallback: Whether empty review should invoke native Save.
        """
        try:
            await self._yield_frame()
            if not self._planning_active(stage, generation):
                return
            structures = []
            scanned = 0
            candidates = 0
            slice_started = time.monotonic()
            for prim in chain(prefetched, prims):
                scanned += 1
                if self._asset_candidate(prim):
                    candidates += 1
                    path = str(prim.GetPath())
                    try:
                        structures.append((path, detector.inspect(stage, path)))
                    except ValueError:
                        pass
                if scanned % 64 == 0 or time.monotonic() - slice_started >= 0.012:
                    self._progress(f"Preparing Save: scanned {scanned} prims, checked {candidates} asset roots...")
                    await self._yield_frame()
                    if not self._planning_active(stage, generation):
                        return
                    slice_started = time.monotonic()
            self._structures = {
                item.composed_root_path: item for _, item in structures if item.status == Eligibility.ELIGIBLE
            }
            eligible = list(self._structures.values())
            uncertain = tuple((path, item) for path, item in structures if item.status == Eligibility.INDETERMINATE)
            if not eligible and not uncertain:
                self._finish_empty_preparation(stage, generation, delegate_fallback)
                return
            if self._baseline is None:
                self._preparing = False
                self._status = "The stage baseline is unavailable: " + (self._baseline_error or "unknown reason")
                self._show_prepared_review()
                return
            self._progress("Preparing Save: comparing authored fields...")
            await self._yield_frame()
            if not self._planning_active(stage, generation):
                return
            deltas = []
            batches = 0
            for batch in collect_authored_deltas_iter(stage, self._baseline):
                batches += 1
                deltas.extend(batch)
                self._progress(f"Preparing Save: compared {batches} batches, found {len(deltas)} changed fields...")
                await self._yield_frame()
                if not self._planning_active(stage, generation):
                    return
            if not deltas and uncertain:
                self._preparing = False
                self._planning_task = None
                self._plans = ()
                self._selection = {}
                locations = "; ".join(f"{path}: {item.reason}" for path, item in uncertain[:2])
                self._status = (
                    f"Unresolved asset structure: {locations}. No files were saved. "
                    "Resolve the listed asset before routing its data changes."
                )
                self._show_prepared_review()
                return
            if (
                "on_omitted" not in signature(iter_targeted_save_plans).parameters
                or "destination_data_changed" not in SaveFieldPreview.__dataclass_fields__
            ):
                self._preparing = False
                self._planning_task = None
                self._plans = ()
                self._selection = {}
                self._validated = None
                self._status = (
                    "Review Save needs the updated authoring library, but this running Kit session still has an "
                    "older version loaded. No files were saved and your stage edits remain untouched. "
                    "Secure the open work before restarting Isaac Sim; Save Main Layer writes only the root file."
                )
                self._show_prepared_review()
                return
            profile = self._load_profile()
            self._progress(f"Preparing Save: routing {len(deltas)} changed fields...")
            await self._yield_frame()
            if not self._planning_active(stage, generation):
                return
            for attempt in range(2):
                plans = []
                core_omissions = []
                planned = iter_targeted_save_plans(
                    stage,
                    self._baseline,
                    deltas,
                    profile,
                    on_omitted=lambda delta, reason: core_omissions.append((delta, reason)),
                )
                while True:
                    batch = tuple(islice(planned, 8))
                    if not batch:
                        break
                    plans.extend(batch)
                    self._progress(f"Preparing Save: routed {len(plans)}/{len(deltas)} fields...")
                    await self._yield_frame()
                    if not self._planning_active(stage, generation):
                        return
                if attempt or not any(plan.reason == "Destination was not captured in the baseline" for plan in plans):
                    break
                # Routing can load a declared but inactive variant destination.
                # Retain its layer handle while extending the live baseline;
                # USD can release a layer that has no active composition arc.
                inactive_layers = []
                for plan in plans:
                    if plan.reason != "Destination was not captured in the baseline":
                        continue
                    source_id = self._structure_for_path(plan.composed_prim_path).source_layer_identifier
                    source_layer = Sdf.Layer.Find(source_id)
                    if source_layer is not None:
                        layer = Sdf.Layer.FindOrOpenRelativeToLayer(source_layer, plan.route.destination)
                        if layer is not None:
                            inactive_layers.append(layer)
                # A nested destination can be loaded while its inactive parent
                # layer is absent from the stage's loaded declaration tree.
                self._baseline = AuthoringBaseline.capture_live(
                    stage, storage=self._storage, resolved_destinations=inactive_layers
                )
            eligible_roots = {item.composed_root_path for item in eligible}
            eligible_layers = {
                identifier
                for item in eligible
                for identifier in (
                    item.source_layer_identifier,
                    *item.engine_layer_identifiers,
                    *item.shared_layer_identifiers,
                )
            }

            def inside(path: str, roots: set[str]) -> bool:
                if not path:
                    return False
                normalized = str(Sdf.Path(path).StripAllVariantSelections())
                return any(
                    normalized == str(Sdf.Path(root).StripAllVariantSelections())
                    or normalized.startswith(str(Sdf.Path(root).StripAllVariantSelections()) + "/")
                    for root in roots
                )

            self._omitted_noops.update(
                delta.id
                for delta, reason in core_omissions
                if reason == "destination_data_unchanged" and delta.layer_identifier in eligible_layers
            )
            owned = tuple(
                plan
                for plan in plans
                if inside(plan.composed_prim_path, eligible_roots)
                and (plan.delta.layer_identifier in eligible_layers or plan.route.status in {"routed", "origin"})
            )
            uncertain_roots = {path for path, _item in uncertain}
            uncertain_sites = {}
            for path in uncertain_roots:
                try:
                    uncertain_sites[path] = tuple(
                        (site.layer_identifier, site.spec_path) for site in inspect_prim(stage, path).sites
                    )
                except ValueError:
                    uncertain_sites[path] = ()

            def affects_uncertain_asset(delta: object) -> bool:
                spec_prim_path = str(Sdf.Path(delta.spec_path).GetPrimPath())
                if inside(spec_prim_path, uncertain_roots):
                    return True
                return any(
                    delta.layer_identifier == layer_id and inside(spec_prim_path, {local_path})
                    for sites in uncertain_sites.values()
                    for layer_id, local_path in sites
                )

            uncertain_edits = tuple(delta for delta in deltas if affects_uncertain_asset(delta))
            pending_asset_edits = any(
                plan.status != "ready" and plan.delta.layer_identifier in eligible_layers for plan in plans
            )
            retained_layer_ids = set()
            if not owned and not uncertain_edits and not pending_asset_edits:
                unresolved_layer_ids = {
                    layer_id for sites in uncertain_sites.values() for layer_id, _local_path in sites
                }
                dirty_asset_layers = tuple(
                    layer
                    for layer in stage.GetUsedLayers()
                    if layer.dirty and layer.identifier in eligible_layers | unresolved_layer_ids
                )
                if not dirty_asset_layers:
                    self._finish_empty_preparation(stage, generation, delegate_fallback)
                    return
                retained_layer_ids.update(layer.identifier for layer in dirty_asset_layers)
            self._profile = profile
            self._planned_profile_path = self._profile_path.get_value_as_string().strip()
            self._profile_fingerprint = hashlib.sha256(profile.to_json().encode()).hexdigest()[:12]
            self._all_plans = tuple(plans)
            self._plans = owned + tuple(plan for plan in plans if plan.status != "ready" and plan not in owned)
            ready = tuple(plan for plan in self._plans if plan.status == "ready")
            self._field_previews = {}
            self._preview_errors = {}
            for index, plan in enumerate(ready):
                self._progress(f"Preparing Save: reviewing field {index + 1}/{len(ready)}...")
                await self._yield_frame()
                if not self._planning_active(stage, generation):
                    return
                try:
                    self._field_previews[plan.delta.id] = preview_targeted_save_plan(
                        stage, self._baseline, plan, selected_plans=ready
                    )
                except (SaveConflictError, OSError, ValueError) as exc:
                    self._preview_errors[plan.delta.id] = str(exc)
            omitted = self._omit_unchanged_destinations()
            retained_layer_ids.update(plan.delta.layer_identifier for plan in ready if plan.delta.id in omitted)
            self._attention_revisions = {}
            self._attention_revision_errors = {}
            attention_ids = retained_layer_ids | {
                plan.delta.layer_identifier for plan in self._plans if plan.status != "ready"
            }
            for identifier in sorted(attention_ids):
                layer = Sdf.Layer.Find(identifier)
                if layer is None or layer.anonymous or not layer.dirty:
                    continue
                self._progress(f"Preparing Save: checking pending layer {Path(identifier).name}...")
                await self._yield_frame()
                if not self._planning_active(stage, generation):
                    return
                try:
                    self._attention_revisions[identifier] = hashlib.sha256(self._storage.read_bytes(layer)).hexdigest()
                except Exception as exc:
                    self._attention_revision_errors[identifier] = str(exc)
            self._selection = {plan.delta.id: ui.SimpleBoolModel(plan.status == "ready") for plan in self._plans}
            ready = tuple(plan for plan in self._plans if plan.status == "ready")
            if self._plans and not ready:
                self._show_needs_attention.set_value(True)
            self._selected_plan_id = ready[0].delta.id if ready else (self._plans[0].delta.id if self._plans else "")
            for plan in ready:
                self._selection[plan.delta.id].add_value_changed_fn(
                    lambda _model, delta_id=plan.delta.id: self._select_review_plan(delta_id)
                )
            self._preparing = False
            self._planning_task = None
            self._status = "Review exact authored fields and destination files before saving."
            if not ready:
                self._status = (
                    "No destination data changes need saving; unchanged source opinions remain authored. "
                    if self._omitted_noops
                    else "No attribute data changes to route; metadata-only edits are not listed. "
                ) + "Save preserves pending edits on their authored layers."
            if uncertain_edits:
                locations = "; ".join(f"{path}: {item.reason}" for path, item in uncertain[:2])
                self._status = (
                    f"Unresolved asset structure ({locations}). No files were saved. "
                    "Save Main Layer writes only the root layer; resolve the asset structure "
                    "before saving physics files."
                )
            self._show_prepared_review()
        except asyncio.CancelledError:
            return
        except Exception as exc:
            if self._planning_active(stage, generation):
                self._preparing = False
                self._planning_task = None
                self._plans = ()
                self._status = f"Save planning failed: {exc}"
                self._show_prepared_review()

    def _show_prepared_review(self) -> None:
        """Reuse the modal window so deferred teardown cannot invalidate its replacement."""
        if self._dialog is not None:
            self._fit_review_dialog(740)
            self._dialog.frame.rebuild()

    def _fit_review_dialog(self, preferred_height: float) -> None:
        """Size and center the review within the current application bounds.

        Args:
            preferred_height: Content height for preparation or the complete review.
        """
        settings = carb.settings.get_settings()
        width = ui.Workspace.get_main_window_width() or settings.get_as_int("/app/window/width") or 1280
        height = ui.Workspace.get_main_window_height() or settings.get_as_int("/app/window/height") or 720
        self._dialog.width = min(1050, max(1, width - 48))
        self._dialog.height = min(preferred_height, max(1, height - 72))
        self._dialog.setPosition(
            max(0, (width - self._dialog.width) / 2), max(0, (height - self._dialog.height - 24) / 2)
        )

    def _delegate_native_after_prepare(self, stage: object, generation: int) -> None:
        """Dispatch native Save once after an async legacy or scene-only result.

        Args:
            stage: Stage captured by the Save request.
            generation: Request generation used to reject stale continuations.
        """
        if not self._planning_active(stage, generation):
            return
        self._preparing = False
        self._planning_task = None
        self._close_dialog()
        self._finish_file_save(fallback=True)

    def _open_dialog(self) -> None:
        self._close_dialog()
        dialog_height = 220 if self._preparing else 740
        self._dialog = ui.Window(
            "Review Save",
            width=1050,
            height=dialog_height,
            flags=(
                ui.WINDOW_FLAGS_MODAL
                | ui.WINDOW_FLAGS_NO_DOCKING
                | ui.WINDOW_FLAGS_NO_SAVED_SETTINGS
                | ui.WINDOW_FLAGS_NO_SCROLLBAR
            ),
        )
        self._dialog.frame.set_build_fn(self._build)
        self._fit_review_dialog(dialog_height)
        dialog = self._dialog
        self._dialog.set_visibility_changed_fn(
            lambda visible: self._on_dialog_visibility(visible) if dialog is self._dialog else None
        )
        self._dialog.set_key_pressed_fn(self._on_dialog_key)
        self._dialog.focus()

    def _on_dialog_visibility(self, visible: bool) -> None:
        """Cancel preparation immediately when the modal is closed.

        Args:
            visible: Whether the review window remains visible.
        """
        if not visible and self._preparing:
            self._cancel_planning()
        if not visible and self._profile_picker is None and not self._validation_section.browsing_report:
            self._native_save = None
            self._save_before_transition = False

    def _on_dialog_key(self, key: int, flags: int, down: bool) -> None:
        """Dismiss the review with Escape without writing.

        Args:
            key: Keyboard input code.
            flags: Modifier flags.
            down: Whether the key was pressed.
        """
        if down and carb.input.KeyboardInput(key) == carb.input.KeyboardInput.ESCAPE:
            self._cancel()

    @staticmethod
    def _retire_tree_objects(delegate: _SaveTreeDelegate | None, model: _SaveTreeModel | None) -> None:
        """Keep native tree callbacks alive until its replaced frame finishes drawing.

        Args:
            delegate: Previous Python delegate owned by the retired TreeView.
            model: Previous model queried by the retired TreeView.
        """
        if delegate is None or model is None:
            return

        async def release_after_frames() -> None:
            """Hold the Python callback objects for two rendered Kit frames."""
            _keep_alive = (delegate, model)
            await omni.kit.app.get_app().next_update_async()
            await omni.kit.app.get_app().next_update_async()
            del _keep_alive

        asyncio.ensure_future(release_after_frames())

    def _close_dialog(self) -> None:
        self._validation_section.close()
        self._cancel_bulk()
        self._remember_tree_expansion()
        self._retire_tree_objects(self._tree_delegate, self._tree_model)
        self._tree_model = None
        self._tree = None
        self._tree_expansion_ready = False
        if self._dialog is not None:
            dialog = self._dialog
            self._dialog = None
            defer_window_destroy(dialog)

    def _set_picker_status(self, message: str) -> None:
        """Update progress on the existing picker without rebuilding its rows.

        Args:
            message: Short actionable progress or cancellation status.
        """
        self._picker_status = message
        if self._picker_footer is not None:
            self._picker_footer.text = message

    def _cancel_bulk(self, reason: str = "") -> None:
        """Invalidate pending bulk previews before a picker or stage changes.

        Args:
            reason: Optional status shown when the picker stays open.
        """
        self._bulk_generation += 1
        task = self._bulk_task
        self._bulk_task = None
        if task is not None and not task.done():
            try:
                current = asyncio.current_task()
            except RuntimeError:
                current = None
            if task is not current:
                task.cancel()
        if reason and self._picker is not None:
            self._set_picker_status(reason)

    def _close_picker(self) -> None:
        self._cancel_bulk()
        self._picker_sites = ()
        self._picker_plan = None
        self._picker_selected_identifier = None
        self._picker_highlights = {}
        self._picker_actions = ()
        self._picker_footer = None
        if self._picker is not None:
            picker = self._picker
            self._picker = None
            defer_window_destroy(picker)

    def _cancel(self) -> None:
        self._native_save = None
        self._save_before_transition = False
        self._cancel_planning()
        self._close_main_confirm()
        self._close_picker()
        self._close_profile_picker()
        self._close_dialog()

    def _select_review_plan(self, delta_id: str) -> None:
        """Show one field in the fixed detail pane without changing inclusion.

        Args:
            delta_id: Authored delta identifier of the selected row.
        """
        if delta_id == self._selected_plan_id:
            return
        prior = self._selected_plan_id
        self._selected_plan_id = delta_id
        for rectangle in self._tree_highlights.get(prior, ()):
            rectangle.visible = False
        for rectangle in self._tree_highlights.get(delta_id, ()):
            rectangle.visible = True
        if self._detail_frame is not None:
            self._detail_frame.rebuild()

    def _on_rows_scroll(self, position: float) -> None:
        """Remember the table position across row and detail rebuilds.

        Args:
            position: Current vertical table offset.
        """
        self._rows_scroll_y = position

    def _selected_review_plan(self) -> object | None:
        """Return the selected visible plan or the first useful fallback.

        Returns:
            Selected ready/deferred field plan, if any.
        """
        ready = tuple(plan for plan in self._plans if plan.status == "ready")
        visible = self._plans if self._show_needs_attention.get_value_as_bool() else ready
        if not visible:
            return None
        for plan in visible:
            if plan.delta.id == self._selected_plan_id:
                return plan
        self._selected_plan_id = visible[0].delta.id
        return visible[0]

    def _build(self) -> None:
        self._remember_tree_expansion()
        with ui.ZStack():
            ui.Rectangle(style={"background_color": _SURFACE})
            with ui.VStack(spacing=6):
                if self._preparing:
                    ui.Label("Preparing Save", height=42, style={"color": _TEXT, "font_size": 18})
                    ui.Label(self._status, height=35, style={"color": _MUTED})
                    ui.Label("Cancel, Esc, or closing this window writes nothing.", height=24, style={"color": _MUTED})
                    ui.Button("Cancel", identifier="save_cancel_preparation", clicked_fn=self._cancel)
                    return
                with ui.ZStack(height=40):
                    ui.Rectangle(style={"background_color": _HEADER})
                    ui.Label("Review Save  |  selected authored fields", style={"color": _TEXT, "font_size": 18})
                with ui.HStack(width=ui.Fraction(1), height=28):
                    ui.Label(
                        f"Selected profile: {self._profile.profile_name if self._profile else 'Unavailable'}",
                        width=225,
                        style={"color": _TEXT},
                        elided_text=True,
                    )
                    ui.StringField(
                        model=self._profile_path,
                        width=ui.Fraction(1),
                        identifier="save_profile_path",
                        tooltip=(
                            "Selected JSON profile. Press Enter after typing a path to replan. "
                            f"Reviewed sha256: {self._profile_fingerprint or 'unavailable'}"
                        ),
                    )
                    ui.Button(
                        image_url=FOLDER_ICON_URL,
                        image_width=18,
                        text="",
                        width=34,
                        identifier="save_browse_profile",
                        tooltip="Browse for a JSON profile",
                        clicked_fn=self._browse_profile,
                    )
                self._validation_section.build(self._dialog)
                deferred_count = sum(plan.status != "ready" for plan in self._plans)
                if deferred_count or self._override_omitted:
                    with ui.HStack(height=24):
                        if deferred_count:
                            ui.CheckBox(
                                model=self._show_needs_attention,
                                width=22,
                                identifier="save_show_needs_attention",
                                style={"background_color": cl("#55575B"), "color": cl("#F4F4F5")},
                            )
                            ui.Label(f"Needs attention ({deferred_count})", style={"color": _MUTED})
                        if self._override_omitted:
                            ui.Spacer()
                            ui.Button(
                                f"Restore suggestions ({len(self._override_omitted)})",
                                width=190,
                                height=24,
                                identifier="save_restore_omitted",
                                clicked_fn=self._replan_profile,
                                tooltip="Replan this review and reset destination overrides; authored source opinions remain unchanged.",
                            )
                visible = tuple(
                    plan
                    for plan in self._plans
                    if plan.status == "ready" or self._show_needs_attention.get_value_as_bool()
                )
                names_by_prim = {}
                for plan in visible:
                    if plan.property_name:
                        names_by_prim.setdefault(plan.composed_prim_path, []).append(plan.property_name)
                display_by_prim = {
                    path: property_labels(self._stage.GetPrimAtPath(path), tuple(dict.fromkeys(names)))
                    for path, names in names_by_prim.items()
                }
                labels = {}
                for plan in visible:
                    if not plan.property_name:
                        labels[plan.delta.id] = self._field_label(plan)
                        continue
                    name = display_by_prim[plan.composed_prim_path][plan.property_name]
                    labels[plan.delta.id] = (
                        name if plan.delta.field in {"default", "attributeSpec"} else f"{name} [{plan.delta.field}]"
                    )
                self._retire_tree_objects(self._tree_delegate, self._tree_model)
                self._tree_model = _SaveTreeModel(visible, labels)
                self._tree_expansion_ready = False
                self._tree_highlights = {}
                self._tree_disclosure_verticals = {}
                with ui.ScrollingFrame(
                    width=ui.Fraction(1),
                    height=ui.Fraction(1),
                    scroll_y=self._rows_scroll_y,
                    scroll_y_changed_fn=self._on_rows_scroll,
                    identifier="save_table",
                    style={"background_color": _SURFACE},
                ) as table:
                    self._rows_scroll = table
                    self._tree = ui.TreeView(
                        self._tree_model,
                        delegate=self._tree_delegate,
                        root_visible=False,
                        header_visible=True,
                        columns_resizable=True,
                        column_widths=[ui.Fraction(1), ui.Pixel(165), ui.Pixel(250), ui.Pixel(100)],
                        min_column_widths=[420, 120, 200, 80],
                        identifier="save_tree",
                        style={"background_color": _SURFACE},
                    )
                    self._tree.set_selection_changed_fn(self._on_tree_selection)
                    tree = self._tree
                    model = self._tree_model
                    asyncio.ensure_future(self._expand_review_tree_after_layout(tree, model))
                    if not visible:
                        ui.Label(
                            (
                                f"{deferred_count} field(s) need attention. Select Needs attention to review them."
                                if deferred_count
                                else (
                                    "No destination data changes need saving. Source opinions remain authored."
                                    if self._omitted_noops
                                    else "No attribute changes to review. See the status for the reason."
                                )
                            ),
                            style={"color": _MUTED},
                        )
                self._detail_frame = ui.Frame(height=0, identifier="save_detail_host")
                self._detail_frame.set_build_fn(lambda: self._build_selected_detail(self._selected_review_plan()))
                self._status_label = ui.Label(
                    self._status, height=42, style={"color": _MUTED}, word_wrap=True, tooltip=self._status
                )
                with ui.HStack(height=30):
                    ui.Button("Cancel", clicked_fn=self._cancel)
                    ui.Button("Save (Direct layer save)...", clicked_fn=self._show_main_scope)
                    ui.Button(
                        "Save (Transformer profile driven)",
                        identifier="save_selected",
                        enabled=bool(self._plans or self._attention_revisions or self._attention_revision_errors),
                        tooltip="Save selected routed changes and retain needs-attention edits in their current file layers.",
                        clicked_fn=self._validate_selection,
                    )
                    if self._recovery is not None:
                        ui.Button("Retry Incomplete Save", clicked_fn=self._retry_recovery)

    def _field_label(self, plan: object) -> str:
        """Use the shared native-style property label in the flat Save tree.

        Args:
            plan: Reviewed Save field plan.

        Returns:
            Compact attribute, relationship, or prim field label.
        """
        if plan.delta.field == "apiSchemas" and plan.delta.operation.startswith("delete:"):
            return f"Delete {plan.delta.operation.removeprefix('delete:')}"
        if plan.delta.field == "apiSchemas" and plan.delta.operation.startswith("apply:"):
            return f"Apply {plan.delta.operation.removeprefix('apply:')}"
        if plan.delta.field == "primDefinition":
            return f"Define {plan.composed_prim_path}"
        name = plan.property_name or plan.composed_prim_path
        if plan.property_name and self._stage is not None:
            prim = self._stage.GetPrimAtPath(plan.composed_prim_path)
            name = property_label(prim, plan.property_name)
        if plan.property_name and plan.delta.field in {"default", "attributeSpec"}:
            return name
        return f"{name} [{plan.delta.field}]"

    def _refresh_review_rows(self, delta_ids: tuple[str, ...]) -> None:
        """Repaint changed leaves and detail without rebuilding the tree or scroll.

        Args:
            delta_ids: Changed authored unit identifiers.
        """
        if self._status_label is not None:
            self._status_label.text = self._status
            self._status_label.tooltip = self._status
        if self._tree_model is not None:
            for delta_id in delta_ids:
                item = self._tree_model.leaves.get(delta_id)
                if item is not None:
                    self._tree_model._item_changed(item)
        if self._detail_frame is not None:
            self._detail_frame.rebuild()

    async def _expand_review_tree_after_layout(self, tree: ui.TreeView, model: _SaveTreeModel) -> None:
        """Expand native branches after the TreeView has built its first frame.

        Args:
            tree: Tree widget created by the current review build.
            model: Its immutable branch/leaf hierarchy.
        """
        await omni.kit.app.get_app().next_update_async()
        if tree is not self._tree or model is not self._tree_model:
            return
        for path, branch in model.branches.items():
            expanded = path not in self._collapsed_paths
            tree.set_expanded(branch, expanded, False)
            for vertical in self._tree_disclosure_verticals.get(path, ()):
                vertical.visible = not expanded
        leaf = model.leaves.get(self._selected_plan_id)
        if leaf is not None:
            tree.selection = [leaf]
        self._tree_expansion_ready = True

    def _remember_tree_expansion(self) -> None:
        """Capture native mouse and keyboard disclosure before a full review rebuild."""
        if not self._tree_expansion_ready or self._tree is None or self._tree_model is None:
            return
        for path, branch in self._tree_model.branches.items():
            if self._tree.is_expanded(branch):
                self._collapsed_paths.discard(path)
            else:
                self._collapsed_paths.add(path)

    def _set_tree_branch_expanded(self, item: _SaveTreeItem, expanded: bool) -> None:
        """Persist a prim branch's disclosure state across review rebuilds.

        Args:
            item: Native prim branch item.
            expanded: Requested disclosure state.
        """
        if expanded:
            self._collapsed_paths.discard(item.path)
        else:
            self._collapsed_paths.add(item.path)
        if self._tree is not None:
            self._tree.set_expanded(item, expanded, False)
        for vertical in self._tree_disclosure_verticals.get(item.path, ()):
            vertical.visible = not expanded

    def _toggle_tree_branch(self, item: _SaveTreeItem) -> None:
        """Toggle the current native branch state from the plus/minus button.

        Args:
            item: Prim branch under the button.
        """
        if self._tree is not None:
            self._set_tree_branch_expanded(item, not self._tree.is_expanded(item))

    def _on_tree_selection(self, items: list[_SaveTreeItem]) -> None:
        """Update only the selected-detail host after native tree selection.

        Args:
            items: Currently selected native tree rows.
        """
        if items and items[0].plan is not None:
            self._select_review_plan(items[0].plan.delta.id)

    def _omit_unchanged_destinations(self) -> tuple[str, ...]:
        """Hide only fields whose selected destination has no authored data change.

        Returns:
            Identifiers removed from the active review and Save selection.
        """
        omitted = tuple(
            plan.delta.id
            for plan in self._plans
            if plan.status == "ready"
            and plan.delta.field == "attributeSpec"
            and (preview := self._field_previews.get(plan.delta.id)) is not None
            and preview.status == "ready"
            and preview.destination_data_changed is False
        )
        if not omitted:
            return ()
        omitted_set = set(omitted)
        self._plans = tuple(plan for plan in self._plans if plan.delta.id not in omitted_set)
        self._omitted_noops.update(omitted_set)
        for delta_id in omitted:
            self._selection.pop(delta_id, None)
        if self._selected_plan_id in omitted_set:
            self._selected_plan_id = ""
        return omitted

    def _plan_delta_text(self, plan: object) -> str:
        """Summarize the selected destination's primary value change.

        Args:
            plan: Reviewed authored unit.

        Returns:
            Compact destination delta or conservative status.
        """
        preview = self._field_previews.get(plan.delta.id)
        if preview is None:
            return "Preview unavailable"
        if preview.status != "ready":
            return "Route unresolved"
        if plan.delta.field == "attributeSpec":
            if not preview.destination_primary_default_changed:
                return "Attribute updated"
            before = preview.destination_primary_current_text
            after = preview.destination_primary_proposed_text
        else:
            before = preview.destination_current_text
            after = preview.destination_proposed_text
        return f"{before.replace('(no local opinion)', '-')} -> {after.replace('(no local opinion)', '-')}"

    def _build_tree_cell(self, item: _SaveTreeItem, column: int) -> None:
        """Paint one compact tree cell with explicit hierarchy spacing.

        Args:
            item: Prim branch or authored-field leaf.
            column: Visible column index.
        """
        plan = item.plan
        if plan is None:
            with ui.ZStack(
                height=32,
                identifier=(
                    "save_branch_row_" + hashlib.sha256(item.path.encode()).hexdigest()[:12] if column == 0 else ""
                ),
            ):
                ui.Rectangle(style={"background_color": _HEADER})
                if column == 0:
                    depth = max(0, item.path.count("/") - 1)
                    branch_digest = hashlib.sha256(item.path.encode()).hexdigest()[:12]
                    with ui.HStack(height=32):
                        ui.Spacer(width=26 + depth * 18, identifier="save_indent_prim_" + branch_digest)
                        with ui.ZStack(width=10, height=32):
                            with ui.VStack(width=10, height=32):
                                ui.Spacer(height=11)
                                with ui.ZStack(width=10, height=10):
                                    ui.Rectangle(
                                        width=10,
                                        height=10,
                                        identifier="save_branch_background_" + branch_digest,
                                        style={"background_color": cl("#77878A"), "border_radius": 2},
                                    )
                                    with ui.VStack(width=10, height=10):
                                        ui.Spacer(height=4)
                                        with ui.HStack(height=2):
                                            ui.Spacer()
                                            ui.Rectangle(
                                                width=6,
                                                height=2,
                                                identifier="save_branch_horizontal_" + branch_digest,
                                                style={"background_color": cl("#1F2123")},
                                            )
                                            ui.Spacer()
                                        ui.Spacer()
                                    with ui.VStack(width=10, height=10):
                                        ui.Spacer(height=2)
                                        with ui.HStack(height=6):
                                            ui.Spacer()
                                            vertical = ui.Rectangle(
                                                width=2,
                                                height=6,
                                                visible=item.path in self._collapsed_paths,
                                                identifier="save_branch_vertical_" + branch_digest,
                                                style={"background_color": cl("#1F2123")},
                                            )
                                            ui.Spacer()
                                        ui.Spacer()
                                    self._tree_disclosure_verticals.setdefault(item.path, []).append(vertical)
                                ui.Spacer()
                            ui.InvisibleButton(
                                identifier="save_expand_" + branch_digest,
                                clicked_fn=lambda branch=item: self._toggle_tree_branch(branch),
                                tooltip="Expand or collapse " + item.path,
                            )
                        ui.Spacer(width=8)
                        ui.Label(
                            item.label,
                            identifier="save_prim_" + branch_digest,
                            style={"color": _TEXT},
                            tooltip=item.path,
                        )
            return
        digest = hashlib.sha256(plan.delta.id.encode()).hexdigest()[:12]
        target = self._overrides.get(plan.delta.id, plan.target_layer_identifier)
        with ui.ZStack(height=32, identifier="save_row_" + digest if column == 0 else "") as cell:
            ui.Rectangle(style={"background_color": _HEADER})
            highlight = ui.Rectangle(
                visible=plan.delta.id == self._selected_plan_id,
                style={"background_color": _SELECTED_ROW},
            )
            self._tree_highlights.setdefault(plan.delta.id, []).append(highlight)
            if column == 0:
                with ui.HStack(height=32):
                    ui.Spacer(
                        width=26 + item.path.count("/") * 18,
                        identifier="save_indent_property_" + digest,
                    )
                    with ui.VStack(width=20, height=32):
                        ui.Spacer()
                        ui.CheckBox(
                            model=self._selection[plan.delta.id],
                            width=20,
                            height=20,
                            enabled=plan.status == "ready",
                            identifier="save_include_" + digest,
                            style={"background_color": cl("#55575B"), "color": cl("#F4F4F5")},
                        )
                        ui.Spacer()
                    ui.Spacer(width=8)
                    ui.Label(
                        item.label,
                        identifier="save_property_" + digest,
                        style={
                            "color": (
                                save_operation_color(plan.delta.field, plan.delta.operation)
                                if plan.status == "ready"
                                else _MUTED
                            )
                        },
                        elided_text=True,
                        tooltip=(
                            f"{plan.composed_prim_path}.{plan.property_name} "
                            f"[{plan.delta.field}] | source {plan.delta.spec_path}"
                        ),
                    )
            elif column == 1:
                ui.Label(
                    self._plan_delta_text(plan) if plan.status == "ready" else "Needs attention",
                    style={
                        "color": (
                            save_operation_color(plan.delta.field, plan.delta.operation)
                            if plan.status == "ready"
                            else _MUTED
                        )
                    },
                    elided_text=True,
                )
            elif column == 2 and plan.status == "ready":
                with ui.HStack(height=32):
                    ui.Spacer(width=5)
                    ui.Label(
                        self._display_layer_path(target),
                        width=ui.Fraction(1),
                        identifier="save_target_" + digest,
                        style={"color": _TEXT},
                        elided_text=True,
                        tooltip=f"Chosen: {target}\nSuggested: {plan.target_layer_identifier}",
                    )
                    if target == plan.target_layer_identifier:
                        ui.Label(
                            "(suggested)",
                            width=78,
                            identifier="save_suggested_" + digest,
                            style={"color": _MUTED},
                            tooltip=plan.target_layer_identifier,
                        )
                    with ui.VStack(width=18, height=32, identifier="save_caret_gutter_" + digest):
                        ui.Spacer()
                        with ui.HStack(height=6):
                            ui.Spacer()
                            ui.Triangle(
                                width=8,
                                height=6,
                                alignment=ui.Alignment.CENTER_BOTTOM,
                                identifier="save_caret_" + digest,
                                style={"background_color": _TEXT},
                            )
                            ui.Spacer()
                        ui.Spacer()
                    ui.Spacer(width=4)
                ui.InvisibleButton(
                    identifier="save_choose_" + digest,
                    clicked_fn=lambda p=plan: self._show_picker(p),
                    tooltip=f"Choose destination for {plan.property_name}: {target}. Suggested: {plan.target_layer_identifier}",
                )
            elif column == 2:
                ui.Label("Needs attention", style={"color": _MUTED}, tooltip=plan.reason)
            elif column == 3:
                ui.Label(
                    (
                        "User override"
                        if plan.delta.id in self._overrides
                        else ("Ready" if plan.status == "ready" else "Needs attention")
                    ),
                    style={"color": _MUTED},
                    elided_text=True,
                    tooltip=plan.reason,
                )
        cell.set_mouse_pressed_fn(lambda *_args, delta_id=plan.delta.id: self._select_review_plan(delta_id))

    def _set_detail_collapsed(self, collapsed: bool) -> None:
        """Preserve detail expansion when another attribute row is selected.

        Args:
            collapsed: Current native foldout state.
        """
        self._detail_expanded = not collapsed

    @staticmethod
    def _build_detail_header(collapsed: bool, title: str) -> None:
        """Render the selected full prim path as the foldout's only header.

        Args:
            collapsed: Whether the selected-field details are hidden.
            title: Full selected occurrence and property path.
        """
        with ui.HStack(height=32):
            ui.Spacer(width=8)
            with ui.VStack(width=16):
                ui.Spacer()
                ui.Triangle(
                    width=12,
                    height=12,
                    alignment=ui.Alignment.RIGHT_CENTER if collapsed else ui.Alignment.CENTER_BOTTOM,
                    style={"background_color": _ACCENT},
                )
                ui.Spacer()
            ui.Spacer(width=6)
            ui.Label(title, style={"color": _ACCENT}, word_wrap=True, tooltip=title)

    @staticmethod
    def _build_detail_value(label: str, value: str, identifier: str = "") -> None:
        """Align one exact local field value under its source or destination.

        Args:
            label: Before/current/after field label.
            value: Exact authored field display value.
            identifier: Optional stable widget identifier.
        """
        with ui.HStack(height=22):
            ui.Label(label, width=95, style={"color": _MUTED})
            ui.Label(value, identifier=identifier, style={"color": _TEXT}, elided_text=True, tooltip=value)

    def _build_selected_detail(self, plan: object | None) -> None:
        """Build the initially collapsed detail panel for one selected field.

        Args:
            plan: Selected visible ready or deferred plan, if any.
        """
        if plan is None:
            ui.Label("Select a field to inspect its save route and exact opinions.", style={"color": _MUTED})
            return
        selected_path = (
            f"{plan.composed_prim_path}.{plan.property_name}" if plan.property_name else plan.composed_prim_path
        )
        field_suffix = (
            f" [{plan.delta.field}]"
            if plan.delta.field not in {"default", "attributeSpec"} or not plan.property_name
            else ""
        )
        title = f"Selected: {selected_path}{field_suffix}"
        detail = ui.CollapsableFrame(
            title,
            collapsed=not self._detail_expanded,
            height=0,
            identifier="save_detail_panel",
            tooltip=title,
            collapsed_changed_fn=self._set_detail_collapsed,
            style={"background_color": _HEADER, "secondary_color": _HEADER},
        )
        detail.set_build_header_fn(self._build_detail_header)
        with detail:
            with ui.VStack(spacing=5):
                if plan.status != "ready":
                    ui.Label(f"Needs attention: {plan.reason}", style={"color": _MUTED}, word_wrap=True)
                    ui.Label("This field stays pending after selected Save.", style={"color": _MUTED})
                    return
                target = self._overrides.get(plan.delta.id, plan.target_layer_identifier)
                preview = self._field_previews.get(plan.delta.id)
                digest = hashlib.sha256(plan.delta.id.encode()).hexdigest()[:12]
                if preview is None:
                    ui.Label(
                        "Field preview unavailable: " + self._preview_errors.get(plan.delta.id, "still preparing"),
                        style={"color": _MUTED},
                    )
                else:
                    with ui.HStack(height=155, spacing=12):
                        with ui.VStack(width=ui.Fraction(1), spacing=4, identifier="save_source_values_" + digest):
                            ui.Label("SOURCE", style={"color": _MUTED})
                            ui.Label(
                                f"{self._display_layer_path(plan.delta.layer_identifier)}  {plan.delta.spec_path}",
                                identifier="save_source_path_" + digest,
                                style={"color": _TEXT},
                                elided_text=True,
                                tooltip=f"{plan.delta.layer_identifier}  {plan.delta.spec_path}",
                            )
                            self._build_detail_value("Baseline", preview.source_baseline_text)
                            self._build_detail_value("Current", preview.source_current_text)
                            self._build_detail_value("After Save", preview.source_proposed_text)
                        with ui.VStack(width=ui.Fraction(1), spacing=4, identifier="save_destination_values_" + digest):
                            ui.Label("DESTINATION", style={"color": _MUTED})
                            destination_path = preview.destination_spec_path or "<unresolved>"
                            ui.Label(
                                f"{self._display_layer_path(target)}  {destination_path}",
                                identifier="save_destination_path_" + digest,
                                style={"color": _TEXT},
                                elided_text=True,
                                tooltip=f"{target}  {destination_path}",
                            )
                            self._build_detail_value("Baseline", preview.destination_baseline_text)
                            self._build_detail_value("Current", preview.destination_current_text)
                            self._build_detail_value("After Save", preview.destination_proposed_text)
                ui.Label(
                    f"Suggested: {self._display_layer_path(plan.target_layer_identifier)}  |  {plan.route.rule_name or plan.route.reason}",
                    style={"color": _MUTED},
                    elided_text=True,
                    tooltip=plan.target_layer_identifier,
                )
                ui.Label(
                    f"Chosen: {self._display_layer_path(target)}  |  {self._impact_text(plan, target)}",
                    style={"color": _MUTED},
                    elided_text=True,
                    tooltip=target,
                )
                unit = "Whole attribute opinion" if plan.delta.field == "attributeSpec" else plan.delta.field
                ui.Label(
                    f"Save unit: {unit}  |  Schema dependency: {', '.join(getattr(plan, 'dependent_fields', ())) or 'none'}  |  Rule: {plan.route.reason or plan.reason}",
                    style={"color": _MUTED},
                    elided_text=True,
                )
                with ui.HStack(height=24):
                    ui.Label("Fields needing attention remain unsaved in their working layer.", style={"color": _MUTED})
                    if plan.delta.id in self._overrides:
                        ui.Button(
                            "Reset to suggested",
                            width=155,
                            clicked_fn=lambda p=plan: self._reset_destination(p),
                        )

    def _structure_for_path(self, composed_path: str) -> object:
        """Reuse the asset qualification captured during Save preparation.

        Args:
            composed_path: Selected composed prim path.

        Returns:
            Cached structure for the closest asset root, or a fresh result.
        """
        matches = (
            (root, item)
            for root, item in self._structures.items()
            if composed_path == root or composed_path.startswith(root + "/")
        )
        closest = max(matches, key=lambda pair: len(pair[0]), default=None)
        if closest is not None:
            return closest[1]
        result = AssetStructureDetector().inspect(self._stage, composed_path)
        if result.status == Eligibility.ELIGIBLE:
            self._structures[result.composed_root_path] = result
        return result

    def _display_layer_path(self, identifier: str) -> str:
        """Shorten a layer path relative to the reviewed stage's root layer.

        Args:
            identifier: Full local or remote layer identifier.

        Returns:
            Relative asset path when possible, otherwise the original identifier.
        """
        if self._stage is None:
            return identifier
        root = self._stage.GetRootLayer().identifier
        directory = root.rsplit("/", 1)[0] + "/" if "/" in root else ""
        if directory and identifier.startswith(directory):
            return identifier[len(directory) :]
        return identifier

    def _impact_text(self, plan: object, target_id: str) -> str:
        """Describe a destination's composition scope without claiming an exact impact count.

        Args:
            plan: Selected field's routed save plan.
            target_id: Candidate destination layer identifier.

        Returns:
            Conservative composition scope description.
        """
        if not plan.composed_prim_path or not target_id:
            return "Needs attention; no destination impact"
        try:
            asset = self._structure_for_path(plan.composed_prim_path)
        except ValueError:
            return "Composed layer; review its references and variants"
        if target_id == asset.source_layer_identifier:
            return "Asset entry layer; every reference to this asset may be affected"
        if target_id == asset.base_layer_identifier:
            return "Base asset layer; referenced occurrences may be affected"
        if target_id in asset.shared_layer_identifiers:
            return "Shared layer; every composition using it may be affected"
        if target_id in asset.engine_layer_identifiers:
            return "Variant layer; occurrences selecting it may be affected"
        return "Composed layer; review its references and variants"

    def _show_picker(self, plan: object) -> None:
        self._close_picker()
        self._picker_status = "Mappings are previewed here; complete file validation runs when you select Save."
        self._picker_plan = plan
        try:
            asset = self._structure_for_path(plan.composed_prim_path)
            key = (self._stage_revision, plan.composed_prim_path, asset.source_layer_identifier)
            sites = self._destination_sites_cache.get(key)
            if sites is None:
                sites = discover_destination_sites(
                    self._stage,
                    plan.composed_prim_path,
                    source_layer_identifier=asset.source_layer_identifier,
                    can_edit=self._can_save,
                    include_impact_paths=False,
                )
                self._destination_sites_cache[key] = sites
        except (OSError, ValueError) as exc:
            self._picker_sites = ()
            self._status = f"Destination inventory unavailable: {exc}"
        else:
            # A layer reached through multiple variant paths has one choice.
            # Prefer its writable active mapping when the core reports both.
            by_identifier = {}
            for site in sites:
                current = by_identifier.get(site.layer_identifier)
                if current is None or (site.editable and not current.editable):
                    by_identifier[site.layer_identifier] = site
            if plan.status == "ready" and plan.route.status == "routed":
                from dataclasses import replace

                recommended = by_identifier.get(plan.target_layer_identifier)
                layer = Sdf.Layer.Find(plan.target_layer_identifier)
                if recommended is not None and recommended.state in {"inactive", "unmapped", "unloaded"}:
                    if layer is not None and layer.permissionToEdit and self._can_save(layer):
                        by_identifier[plan.target_layer_identifier] = replace(
                            recommended,
                            state="recommended",
                            editable=True,
                            spec_prim_path=str(Sdf.Path(plan.target_spec_path).GetPrimPath()),
                            reason="Profile destination in an inactive composition branch",
                        )
            self._picker_sites = tuple(by_identifier.values())
        ready_ids = {
            site.layer_identifier
            for site in self._picker_sites
            if site.editable and site.state in {"active", "empty", "recommended"}
        }
        current = self._overrides.get(plan.delta.id)
        preferred = current if current in ready_ids else plan.target_layer_identifier
        self._picker_selected_identifier = preferred if preferred in ready_ids else None
        self._picker_highlights = {}
        self._picker_actions = ()
        self._picker = ui.Window(
            "Choose Attribute Destination",
            width=770,
            height=430,
            flags=ui.WINDOW_FLAGS_MODAL | ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SAVED_SETTINGS,
        )
        self._picker.frame.set_build_fn(self._build_picker)
        self._picker.set_key_pressed_fn(
            lambda key, flags, down: (
                self._close_picker()
                if down and carb.input.KeyboardInput(key) == carb.input.KeyboardInput.ESCAPE
                else None
            )
        )
        self._picker.focus()

    def _build_picker(self) -> None:
        plan = self._picker_plan
        with ui.ZStack():
            ui.Rectangle(style={"background_color": _SURFACE})
            with ui.HStack():
                ui.Spacer(width=8)
                with ui.VStack(spacing=6):
                    ui.Spacer(height=8)
                    ui.Label(
                        f"Destination for {self._field_label(plan)}",
                        height=26,
                        identifier="save_picker_title",
                        style={"color": _TEXT, "font_size": 18},
                    )
                    ui.Label(
                        f"Recommended: {self._display_layer_path(plan.target_layer_identifier)}  |  "
                        f"{plan.route.rule_name or plan.route.reason or 'Default base layer'}",
                        height=22,
                        identifier="save_picker_recommendation",
                        style={"color": _MUTED},
                        elided_text=True,
                        tooltip=plan.target_layer_identifier,
                    )
                    with ui.ScrollingFrame(
                        height=ui.Fraction(1),
                        identifier="save_candidate_list",
                        style={"background_color": _PICKER_LIST},
                    ):
                        with ui.VStack(spacing=5):
                            if not self._picker_sites:
                                ui.Label(
                                    "No destination layers are available for this occurrence.", style={"color": _MUTED}
                                )
                            for site in self._picker_sites:
                                identifier = site.layer_identifier
                                digest = hashlib.sha256(identifier.encode()).hexdigest()[:12]
                                ready = site.editable and site.state in {"active", "empty", "recommended"}
                                relative = self._display_layer_path(identifier)
                                state_text = site.role + ("" if ready else f" / {site.state}")
                                detail = site.reason or self._impact_text(plan, identifier)
                                with ui.ZStack(
                                    height=30,
                                    enabled=ready,
                                    opaque_for_mouse_events=True,
                                    identifier="save_candidate_row_" + digest,
                                ) as row:
                                    ui.Rectangle(style={"background_color": _PICKER_LIST})
                                    highlight = ui.Rectangle(
                                        visible=identifier == self._picker_selected_identifier,
                                        style={"background_color": _SELECTED_ROW},
                                    )
                                    self._picker_highlights[identifier] = highlight
                                    with ui.HStack():
                                        ui.Spacer(width=8)
                                        ui.Label(
                                            relative
                                            + (" (recommended)" if identifier == plan.target_layer_identifier else "")
                                            + f"  |  {state_text}",
                                            identifier="save_candidate_" + digest,
                                            style={"color": _TEXT if ready else _MUTED},
                                            elided_text=True,
                                            tooltip=(
                                                f"{identifier}  |  {site.spec_prim_path or 'no active mapping'}  |  {detail}"
                                            ),
                                        )
                                        ui.Spacer(width=8)
                                if ready:
                                    row.set_mouse_pressed_fn(
                                        lambda _x, _y, button, _m, i=identifier: (
                                            self._select_picker_destination(i) if button == 0 else None
                                        )
                                    )
                                    row.set_key_pressed_fn(
                                        lambda key, _flags, down, i=identifier: (
                                            self._select_picker_destination(i)
                                            if down
                                            and carb.input.KeyboardInput(key)
                                            in {
                                                carb.input.KeyboardInput.ENTER,
                                                carb.input.KeyboardInput.SPACE,
                                            }
                                            else None
                                        )
                                    )
                    self._picker_footer = ui.Label(
                        self._picker_status,
                        height=20,
                        identifier="save_picker_footer",
                        style={"color": _MUTED},
                        elided_text=True,
                        tooltip=self._picker_status,
                    )
                    with ui.HStack(height=28, spacing=6):
                        one = ui.Button(
                            f"Move {self._field_label(plan)} only",
                            width=ui.Fraction(1),
                            tooltip=f"Move only {self._field_label(plan)} to the selected destination.",
                            height=28,
                            enabled=self._picker_selected_identifier is not None,
                            identifier="save_picker_apply_one",
                            clicked_fn=self._apply_picker_choice_one,
                        )
                        bulk = ui.Button(
                            "Move selected fields with same route",
                            width=285,
                            height=28,
                            enabled=self._picker_selected_identifier is not None,
                            identifier="save_picker_apply_bulk",
                            tooltip=(
                                "Apply to selected ready attributes originally suggested for "
                                + self._display_layer_path(plan.target_layer_identifier)
                                + ". Current per-attribute overrides do not change this scope."
                            ),
                            clicked_fn=self._apply_picker_choice_bulk,
                        )
                        self._picker_actions = (one, bulk)
                        ui.Spacer()
                        ui.Button(
                            "Cancel",
                            width=78,
                            height=28,
                            identifier="save_picker_cancel",
                            clicked_fn=self._close_picker,
                        )
                    ui.Spacer(height=8)

                ui.Spacer(width=8)

    def _select_picker_destination(self, identifier: str) -> None:
        """Select a ready layer without running composition or Save previews.

        Args:
            identifier: Candidate layer selected in the picker.
        """
        if self._bulk_task is not None and not self._bulk_task.done():
            self._set_picker_status("Checking selected fields; Cancel stops without changing destinations.")
            return
        if not any(
            site.layer_identifier == identifier and site.editable and site.state in {"active", "empty", "recommended"}
            for site in self._picker_sites
        ):
            return
        previous = self._picker_selected_identifier
        self._picker_selected_identifier = identifier
        if previous in self._picker_highlights:
            self._picker_highlights[previous].visible = False
        self._picker_highlights[identifier].visible = True
        for action in self._picker_actions:
            action.enabled = True
        self._set_picker_status(
            f"Selected {self._display_layer_path(identifier)}. Complete file validation runs when you select Save."
        )

    def _apply_picker_choice_one(self) -> None:
        """Apply the selected layer to the picker origin field."""
        if self._picker is not None and self._picker_plan is not None and self._picker_selected_identifier is not None:
            self._choose_destination(self._picker_plan, self._picker_selected_identifier)

    def _apply_picker_choice_bulk(self) -> None:
        """Apply the selected layer to compatible fields from the original route."""
        if self._picker is not None and self._picker_selected_identifier is not None:
            self._choose_destination_bulk(self._picker_selected_identifier)

    def _preview_destination(self, plan: object, identifier: str, selected: tuple[object, ...]) -> object:
        """Check a candidate mapping without reading files or building save images.

        Args:
            plan: Field whose destination is being changed.
            identifier: Candidate layer identifier.
            selected: Selected field group for overlap-aware preview.

        Returns:
            Lightweight core preview of the requested destination.
        """
        overrides = dict(self._overrides)
        if identifier == plan.target_layer_identifier:
            overrides.pop(plan.delta.id, None)
        else:
            overrides[plan.delta.id] = identifier
        return preview_targeted_save_plan(
            self._stage,
            self._baseline,
            plan,
            selected_plans=selected,
            overrides=overrides,
        )

    def _choose_destination(self, plan: object, identifier: str) -> None:
        self._cancel_bulk()
        selected = (plan,)
        try:
            preview = self._preview_destination(plan, identifier, selected)
        except (SaveConflictError, OSError, ValueError) as exc:
            self._status = f"Destination rejected: {exc}"
        else:
            if preview.status != "ready":
                self._status = f"Destination rejected: {preview.reason or preview.status}"
            else:
                if identifier == plan.target_layer_identifier:
                    self._overrides.pop(plan.delta.id, None)
                else:
                    self._overrides[plan.delta.id] = identifier
                self._field_previews[plan.delta.id] = preview
                self._preview_errors.pop(plan.delta.id, None)
                self._validated = None
                omitted = self._omit_unchanged_destinations()
                self._override_omitted.update(omitted)
                self._status = (
                    f"{self._field_label(plan)} has no data change at {self._display_layer_path(identifier)} "
                    "and was omitted from this Save. Its source opinion remains authored; "
                    "Restore suggestions to review it again."
                    if omitted
                    else (
                        f"Destination: {self._display_layer_path(identifier)}; {self._impact_text(plan, identifier)}. "
                        "Complete file validation runs when you select Save."
                    )
                )
                self._close_picker()
        if self._dialog is not None:
            if plan.delta.id in self._omitted_noops:
                self._dialog.frame.rebuild()
            else:
                self._refresh_review_rows((plan.delta.id,))

    def _choose_destination_bulk(self, identifier: str) -> None:
        """Schedule a reviewed bulk destination choice after the click returns.

        Args:
            identifier: Candidate layer chosen in the owned picker.
        """
        if self._bulk_task is not None and not self._bulk_task.done():
            self._set_picker_status("Checking selected fields; Cancel stops without changing destinations.")
            if self._picker is not None:
                self._picker.focus()
            return
        origin = self._picker_plan.target_layer_identifier
        selected = tuple(
            plan
            for plan in self._plans
            if plan.status == "ready"
            and plan.target_layer_identifier == origin
            and self._selection.get(plan.delta.id) is not None
            and self._selection[plan.delta.id].get_value_as_bool()
        )
        if not selected:
            self._set_picker_status("Select a ready field originally suggested for this attribute's reference layer.")
            return
        stage = self._stage
        baseline = self._baseline
        picker = self._picker
        dialog = self._dialog
        plans = self._plans
        revision = self._stage_revision
        profile_path = self._profile_path.get_value_as_string().strip()
        overrides_before = dict(self._overrides)
        selected_ids = tuple(plan.delta.id for plan in selected)
        self._bulk_generation += 1
        generation = self._bulk_generation
        self._set_picker_status(f"Checking {len(selected)} selected field(s); Cancel stops without changes...")

        def active() -> bool:
            """Reject a continuation after a stage, selection, or review change.

            Returns:
                Whether the captured review still owns the bulk operation.
            """
            current_ids = tuple(
                plan.delta.id
                for plan in self._plans
                if plan.status == "ready"
                and plan.target_layer_identifier == origin
                and self._selection.get(plan.delta.id) is not None
                and self._selection[plan.delta.id].get_value_as_bool()
            )
            return bool(
                generation == self._bulk_generation
                and self._stage_revision == revision
                and stage is self._stage
                and stage is self._context.get_stage()
                and baseline is self._baseline
                and plans is self._plans
                and picker is self._picker
                and picker is not None
                and picker.visible
                and dialog is self._dialog
                and dialog is not None
                and dialog.visible
                and profile_path == self._profile_path.get_value_as_string().strip()
                and overrides_before == self._overrides
                and selected_ids == current_ids
            )

        def still_active() -> bool:
            """Leave an actionable message when an open review changes mid-batch.

            Returns:
                Whether preview work can continue safely.
            """
            if active():
                return True
            if generation == self._bulk_generation and picker is self._picker:
                self._set_picker_status("Review changed; choose a destination again.")
            return False

        async def review_bulk() -> None:
            """Preview bounded field batches, then apply one atomic UI update."""
            try:
                await self._yield_frame()
                if not still_active():
                    return
                context = SavePreviewContext(stage, baseline)
                tentative = dict(overrides_before)
                for plan in selected:
                    if identifier == plan.target_layer_identifier:
                        tentative.pop(plan.delta.id, None)
                    else:
                        tentative[plan.delta.id] = identifier
                compatible = []
                skipped = []
                chunk_started = time.perf_counter()
                for index, plan in enumerate(selected):
                    if index and (index % 4 == 0 or time.perf_counter() - chunk_started >= 0.008):
                        self._set_picker_status(f"Checking {index}/{len(selected)} selected fields...")
                        await self._yield_frame()
                        if not still_active():
                            return
                        chunk_started = time.perf_counter()
                    try:
                        preview = context.preview(plan, selected_plans=selected, overrides=tentative)
                    except (SaveConflictError, OSError, ValueError) as exc:
                        if not still_active():
                            return
                        skipped.append(f"{self._field_label(plan)}: {exc}")
                        continue
                    if not still_active():
                        return
                    if preview.status != "ready":
                        skipped.append(f"{self._field_label(plan)}: {preview.reason or preview.status}")
                        continue
                    compatible.append(plan)
                if not still_active():
                    return
                if not compatible:
                    message = f"No selected fields accept {self._display_layer_path(identifier)}. " + "; ".join(
                        skipped[:2]
                    )
                    self._status = message
                    self._set_picker_status(message)
                    return
                final_overrides = dict(overrides_before)
                for plan in compatible:
                    if identifier == plan.target_layer_identifier:
                        final_overrides.pop(plan.delta.id, None)
                    else:
                        final_overrides[plan.delta.id] = identifier
                previews = {}
                chunk_started = time.perf_counter()
                for index, plan in enumerate(compatible):
                    if index == 0 or index % 4 == 0 or time.perf_counter() - chunk_started >= 0.008:
                        self._set_picker_status(f"Confirming {index + 1}/{len(compatible)} compatible fields...")
                        await self._yield_frame()
                        if not still_active():
                            return
                        chunk_started = time.perf_counter()
                    try:
                        preview = context.preview(plan, selected_plans=selected, overrides=final_overrides)
                    except (SaveConflictError, OSError, ValueError) as exc:
                        if not still_active():
                            return
                        message = f"Bulk choice changed during review: {self._field_label(plan)}: {exc}. No destinations changed."
                        self._status = message
                        self._set_picker_status(message)
                        return
                    if not still_active():
                        return
                    if preview.status != "ready":
                        message = (
                            f"Bulk choice changed during review: {self._field_label(plan)}: "
                            f"{preview.reason or preview.status}. No destinations changed."
                        )
                        self._status = message
                        self._set_picker_status(message)
                        return
                    previews[plan.delta.id] = preview
                # Give queued USD notices one Kit frame before the atomic UI update.
                await self._yield_frame()
                if not still_active():
                    return
                self._overrides = final_overrides
                self._field_previews.update(previews)
                omitted = self._omit_unchanged_destinations()
                self._override_omitted.update(omitted)
                self._validated = None
                self._status = (
                    f"{self._display_layer_path(identifier)}: updated {len(compatible) - len(omitted)} selected "
                    f"field(s), omitted {len(omitted)} with no destination data change, skipped {len(skipped)}. "
                    + "; ".join(skipped[:2])
                    + " Source opinions for omitted fields remain authored. "
                    "Complete file validation runs when you select Save."
                )
                self._bulk_task = None
                self._close_picker()
                if self._dialog is not None:
                    if omitted:
                        self._dialog.frame.rebuild()
                    else:
                        self._refresh_review_rows(tuple(previews))
            except asyncio.CancelledError:
                return
            except (SaveConflictError, OSError, ValueError) as exc:
                if generation == self._bulk_generation and picker is self._picker:
                    message = f"Bulk destination review failed: {exc}. No destinations changed."
                    self._status = message
                    self._set_picker_status(message)
            finally:
                if self._bulk_task is asyncio.current_task():
                    self._bulk_task = None

        self._bulk_task = asyncio.ensure_future(review_bulk())

    def _reset_destination(self, plan: object) -> None:
        self._cancel_bulk()
        self._overrides.pop(plan.delta.id, None)
        try:
            self._field_previews[plan.delta.id] = preview_targeted_save_plan(
                self._stage,
                self._baseline,
                plan,
                selected_plans=(plan,),
            )
            self._preview_errors.pop(plan.delta.id, None)
        except (SaveConflictError, OSError, ValueError) as exc:
            self._field_previews.pop(plan.delta.id, None)
            self._preview_errors[plan.delta.id] = str(exc)
        self._validated = None
        self._status = f"Restored profile suggestion for {plan.property_name}."
        if self._dialog is not None:
            self._refresh_review_rows((plan.delta.id,))

    def _show_main_scope(self) -> None:
        root = self._stage.GetRootLayer() if self._stage is not None else None
        if root is None:
            return
        self._close_main_confirm()
        self._main_confirm = ui.Window(
            "Direct layer save — Main layer only",
            width=620,
            height=260 if not root.realPath else 230,
            flags=ui.WINDOW_FLAGS_MODAL | ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SAVED_SETTINGS,
        )
        self._main_confirm.frame.set_build_fn(self._build_main_scope)
        self._main_confirm.set_key_pressed_fn(
            lambda key, flags, down: (
                self._close_main_confirm()
                if down and carb.input.KeyboardInput(key) == carb.input.KeyboardInput.ESCAPE
                else None
            )
        )
        self._main_confirm.focus()

    def _build_main_scope(self) -> None:
        root = self._stage.GetRootLayer()
        changes = (
            [
                delta
                for delta in collect_authored_deltas(self._stage, self._baseline)
                if delta.layer_identifier == root.identifier
            ]
            if self._baseline is not None
            else []
        )
        with ui.ZStack():
            ui.Rectangle(style={"background_color": _SURFACE})
            with ui.VStack(height=0, spacing=12, margin=16):
                ui.Label(
                    "Save every current change in the main layer",
                    height=26,
                    style={"color": _TEXT, "font_size": 18},
                )
                ui.Label(f"File: {root.identifier}", height=22, style={"color": _TEXT}, elided_text=True)
                ui.Label(
                    f"Scope: all fields in this one layer, including {len(changes)} tracked changed fields."
                    " Other dirty layers remain pending.",
                    style={"color": _MUTED},
                    height=48,
                    word_wrap=True,
                )
                if not root.realPath:
                    ui.Label(
                        "Anonymous main layer: Save As will choose its destination.",
                        height=22,
                        style={"color": _MUTED},
                    )
                with ui.HStack(height=30):
                    ui.Button("Cancel", clicked_fn=self._close_main_confirm)
                    ui.Button("Save main layer (Direct layer save)", clicked_fn=self._save_main_layer)

    def _save_main_layer(self) -> None:
        root = self._stage.GetRootLayer() if self._stage is not None else None
        if root is None:
            return
        if not root.realPath:
            self._close_main_confirm()
            self._close_dialog()
            if self._native_save is not None:
                self._finish_file_save(fallback=True)
            else:
                omni.kit.actions.core.execute_action("omni.kit.window.file", "save_as")
            return
        if not root.permissionToSave or omni.usd.is_layer_locked(self._context, root.identifier):
            self._status = f"Main layer is protected: {root.identifier}"
        elif self._context.save_layers("", [root.identifier]):
            self._context.set_pending_edit(
                any(layer.dirty for layer in self._stage.GetUsedLayers() if layer != self._stage.GetSessionLayer())
            )
            self._status = f"Saved all fields in main layer: {root.identifier}"
            self._baseline = (
                advance_baseline_for_persisted_layers(
                    self._stage, self._baseline, (root.identifier,), storage=self._storage
                )
                if self._baseline is not None
                else AuthoringBaseline.capture(self._stage, storage=self._storage)
            )
            self._close_dialog()
            self._finish_file_save()
        else:
            self._status = f"Could not save main layer: {root.identifier}"
        self._close_main_confirm()
        if self._dialog is not None:
            self._dialog.frame.rebuild()

    def _close_main_confirm(self) -> None:
        if self._main_confirm is not None:
            dialog = self._main_confirm
            self._main_confirm = None
            defer_window_destroy(dialog)

    def _refresh_deferred_visibility(self) -> None:
        """Show or hide deferred rows without changing any planned field."""
        if self._dialog is not None and not self._preparing:
            self._dialog.frame.rebuild()

    def _profile_edit_finished(self) -> None:
        """Apply a typed profile path when the editor commits its text."""
        path = self._profile_path.get_value_as_string().strip()
        if not path:
            try:
                self._profile_path.set_value(str(_built_in_profile_path()))
            except FileNotFoundError as exc:
                self._status = str(exc)
                if self._dialog is not None:
                    self._dialog.frame.rebuild()
                return
            path = self._profile_path.get_value_as_string()
        if path != self._planned_profile_path:
            self._replan_profile()

    def _close_profile_picker(self) -> None:
        """Release the owned JSON picker after hiding it immediately."""
        if self._profile_picker is None:
            return
        picker = self._profile_picker
        self._profile_picker = None
        picker.hide()
        if self._dialog is not None and not self._dialog.visible:
            self._dialog.visible = True
            self._dialog.focus()

        async def destroy_after_frame() -> None:
            await omni.kit.app.get_app().next_update_async()
            picker.destroy()

        asyncio.ensure_future(destroy_after_frame())

    def _browse_profile(self) -> None:
        """Let the user choose another JSON profile with Kit's file picker."""
        self._close_profile_picker()
        if self._dialog is not None:
            # FilePickerDialog is nonmodal; hide the modal review before creating it.
            self._dialog.visible = False
        try:
            self._profile_picker = FilePickerDialog(
                "Select Save Profile",
                allow_multi_selection=False,
                apply_button_label="Select",
                click_apply_handler=self._on_profile_picked,
                click_cancel_handler=lambda *_args: self._close_profile_picker(),
                file_extension_options=[(".json", "JSON Files (*.json, *.JSON)")],
                item_filter_fn=lambda item: bool(
                    item and (item.is_folder or os.path.splitext(item.path)[1].lower() == ".json")
                ),
            )
        except Exception as exc:
            if self._dialog is not None:
                self._dialog.visible = True
                self._dialog.focus()
            self._status = f"Could not open profile picker: {exc}"
            self._refresh_review_rows(())
            return
        picker = self._profile_picker
        picker.hide()
        picker.set_visibility_changed_listener(self._on_profile_picker_visibility)
        selected = Path(self._profile_path.get_value_as_string().strip())
        directory = str(selected.parent) + os.sep if selected.parent.is_dir() else ""
        filename = selected.name if directory else ""

        async def show_after_frame() -> None:
            """Release the modal input pane before showing Kit's nonmodal picker."""
            await omni.kit.app.get_app().next_update_async()
            if picker is not self._profile_picker:
                return
            picker.show()
            if directory:
                picker.set_current_directory(directory)
                picker.navigate_to(directory)
                picker.refresh_current_directory()
                picker.set_filename(filename)

        asyncio.ensure_future(show_after_frame())

    def _on_profile_picker_visibility(self, visible: bool) -> None:
        """Restore the owned review if the picker closes via its window chrome.

        Args:
            visible: Current picker-window visibility.
        """
        if not visible and self._profile_picker is not None:
            self._close_profile_picker()

    def _on_profile_picked(self, file_name: str, dir_name: str) -> None:
        """Select a browsed JSON profile and replan before any Save.

        Args:
            file_name: Picked JSON file name.
            dir_name: Directory containing the picked file.
        """
        self._close_profile_picker()
        path = str(Path(dir_name) / file_name)
        self._profile_path.set_value(path)
        self._replan_profile()

    def _load_profile(self) -> RuleProfile:
        """Resolve an explicit JSON preset or the default.

        Returns:
            Loaded rule profile.
        """
        path = self._profile_path.get_value_as_string().strip()
        if not path:
            return _built_in_profile()
        return RuleProfile.from_dict(json.loads(Path(path).read_text()))

    def _replan_profile(self) -> None:
        """Replan a changed profile in the same cancelable preparation flow."""
        stage = self._stage
        if stage is None or self._baseline is None or self._dialog is None:
            return
        self._cancel_planning()
        self._plans = ()
        self._attention_revisions = {}
        self._attention_revision_errors = {}
        self._omitted_noops = set()
        self._override_omitted = set()
        self._field_previews = {}
        self._preview_errors = {}
        self._structures = {}
        self._selection = {}
        self._selected_plan_id = ""
        self._detail_expanded = False
        self._rows_scroll_y = 0.0
        self._overrides = {}
        self._validated = None
        self._preparing = True
        self._progress("Preparing Save: loading profile and reviewing routes...")
        generation = self._planning_generation
        self._planning_task = asyncio.ensure_future(
            self._prepare_save(
                stage,
                generation,
                iter(stage.TraverseAll()),
                [],
                AssetStructureDetector(),
                delegate_fallback=False,
            )
        )

    def _finish_empty_preparation(self, stage: object, generation: int, delegate_fallback: bool) -> None:
        """Finish an empty review without surprising writes on profile replan.

        Args:
            stage: Stage captured by the Save request.
            generation: Request generation used to reject stale continuations.
            delegate_fallback: Whether this is the original Save request.
        """
        if delegate_fallback:
            self._delegate_native_after_prepare(stage, generation)
        elif self._planning_active(stage, generation):
            self._preparing = False
            self._planning_task = None
            self._plans = ()
            self._status = "No eligible asset fields under this profile. Nothing was written."
            self._show_prepared_review()

    def _retry_recovery(self) -> None:
        """Retry a partial save only through the portable recovery token."""
        try:
            result = retry_targeted_save(self._recovery, storage=self._storage)
            self._finish_save_result(result)
        except Exception as exc:
            self._status = f"Recovery stopped: {exc}"
            if self._dialog is not None:
                self._dialog.frame.rebuild()

    def _finish_save_result(self, result: object) -> None:
        """Display persisted files and retain a recovery token.

        Args:
            result: Per-file transaction result.
        """
        self._recovery = result.recovery
        if result.checkpoint is not None:
            self._baseline = result.checkpoint
            revisions = dict(result.checkpoint.disk_digests)
            for identifier in result.persisted:
                if identifier in self._attention_revisions and identifier in revisions:
                    self._attention_revisions[identifier] = revisions[identifier]
        if result.failed or result.recovery is not None:
            self._status = (
                f"Saved {len(result.persisted)} file(s); pending: "
                + ", ".join(Path(item).name for item in result.failed)
                + ". Retry only after resolving the file condition."
            )
        else:
            failed = self._save_attention_layers()
            if failed:
                self._status = "Could not save needs-attention layers: " + ", ".join(failed)
                if self._dialog is not None:
                    self._dialog.frame.rebuild()
                return
            self._status = "Saved: " + ", ".join(Path(item).name for item in result.persisted)
            self._update_pending_edit()
            self._selection = {}
            self._validated = None
            self._close_picker()
            self._close_profile_picker()
            self._close_dialog()
            self._finish_file_save()
            return
        if self._dialog is not None:
            self._dialog.frame.rebuild()

    def _update_pending_edit(self) -> None:
        """Refresh Kit's unsaved indicator after verified layer persistence."""
        if self._stage is not None:
            self._context.set_pending_edit(
                any(layer.dirty for layer in self._stage.GetUsedLayers() if layer != self._stage.GetSessionLayer())
            )

    def _save_attention_layers(self) -> tuple[str, ...]:
        """Persist dirty edit layers holding unresolved authored opinions.

        Returns:
            Layer identifiers and reasons for edits that remain unsaved.
        """
        if self._stage is None:
            return ()
        identifiers = (
            {plan.delta.layer_identifier for plan in self._plans if plan.status != "ready"}
            | self._attention_revisions.keys()
            | self._attention_revision_errors.keys()
        )
        failed = []
        for identifier in sorted(identifiers):
            layer = Sdf.Layer.Find(identifier)
            if layer is None or layer.anonymous or not layer.dirty:
                continue
            if any(
                plan.status == "ready"
                and plan.delta.layer_identifier == identifier
                and (model := self._selection.get(plan.delta.id)) is not None
                and not model.get_value_as_bool()
                for plan in self._plans
            ):
                failed.append(identifier)
                continue
            expected = self._attention_revisions.get(identifier)
            if expected is None:
                reason = self._attention_revision_errors.get(identifier, "storage revision was not reviewed")
                failed.append(f"{identifier} ({reason})")
                continue
            try:
                if not self._can_save(layer):
                    raise SaveConflictError("Layer is protected")
                persist_live_layer_if_revision(layer, expected, storage=self._storage)
            except (SaveConflictError, OSError, PermissionError) as exc:
                failed.append(f"{identifier} ({exc})")
        if not failed and self._baseline is not None and self._baseline.review_layer_text:
            self._baseline = AuthoringBaseline.capture_live(self._stage, storage=self._storage)
        return tuple(failed)

    def _validate_selection(self) -> None:
        if self._bulk_task is not None and not self._bulk_task.done():
            self._status = "Finish or cancel the bulk destination review before saving."
            return
        if self._baseline is None or self._stage is None:
            return
        if self._profile_path.get_value_as_string().strip() != self._planned_profile_path:
            self._status = "Selected profile path changed. Press Enter to review its routes before saving."
            if self._dialog is not None:
                self._dialog.frame.rebuild()
            return
        selected = tuple(
            plan.delta.id
            for plan in self._plans
            if (model := self._selection.get(plan.delta.id)) is not None and model.get_value_as_bool()
        )
        if self._save_before_transition and any(
            plan.status == "ready" and not self._selection[plan.delta.id].get_value_as_bool()
            for plan in self._plans
            if plan.delta.id in self._selection
        ):
            self._status = "Select all ready edits before continuing to another stage or closing, or cancel this Save."
            if self._dialog is not None:
                self._dialog.frame.rebuild()
            return
        try:
            if not selected:
                failed = self._save_attention_layers()
                self._status = (
                    "Could not save needs-attention layers: " + ", ".join(failed)
                    if failed
                    else "Saved pending edits on their authored layers."
                )
                if not failed:
                    self._update_pending_edit()
                    self._close_picker()
                    self._close_profile_picker()
                    self._close_dialog()
                    self._finish_file_save()
                elif self._dialog is not None:
                    self._dialog.frame.rebuild()
                return
            self._validated = validate_targeted_save(
                self._stage,
                self._baseline,
                self._plans,
                selected,
                overrides={key: value for key, value in self._overrides.items() if key in selected},
                can_save=self._can_save,
                storage=self._storage,
            )
            result = commit_targeted_save(self._stage, self._validated, storage=self._storage)
            self._finish_save_result(result)
            if self._stage is not None and self._baseline is not None and self._baseline.review_layer_text:
                self._baseline = AuthoringBaseline.capture_live(self._stage, storage=self._storage)
            return
        except (SaveConflictError, OSError, ValueError) as exc:
            self._validated = None
            self._status = str(exc)
        if self._dialog is not None:
            self._dialog.frame.rebuild()

    def _can_save(self, layer: object) -> bool:
        return bool(layer.permissionToSave and not omni.usd.is_layer_locked(self._context, layer.identifier))
