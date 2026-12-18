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

"""Real Kit adapter checks for mapped editing and interactive Save ownership."""

import asyncio
import hashlib
import os
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import carb.settings
import isaacsim.gui.menu.save_dispatch as save_dispatch
import omni.kit.app
import omni.kit.test
import omni.kit.ui_test.input
import omni.kit.ui_test.vec2
import omni.kit.undo
import omni.ui as ui
import omni.usd
from isaacsim.asset.transformer.authoring import EditConflictError, inspect_prim, plan_property_edit
from isaacsim.asset.transformer.authoring.save_preview import SavePreviewContext
from isaacsim.asset.transformer.models import RuleProfile
from isaacsim.asset.transformer.ui.authoring_inspector import (
    AuthorPropertyEditCommand,
    LayerStackInspector,
    _layer_editable,
)
from isaacsim.asset.transformer.ui.property_labels import property_label, property_labels
from isaacsim.asset.transformer.ui.save_review import SaveCoordinator
from isaacsim.asset.transformer.ui.save_settings import (
    DEFAULT_SAVE_PROFILE_SETTING,
    DIRECT_LAYER_SAVE,
    PROFILE_DRIVEN_SAVE,
    SAVE_BEHAVIOR_SETTING,
)
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class TestAuthoringAdapter(omni.kit.test.AsyncTestCase):
    """Exercise the host view against a real USD context and Kit undo stack."""

    async def test_preparation_failures_expand_and_center_the_complete_review(self) -> None:
        """Missing profiles and baselines leave actionable footer controls inside the application."""
        root = self._open_structured_asset()
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            for failure in ("profile", "baseline"):
                coordinator = SaveCoordinator()
                try:
                    stage = self.context.get_stage()
                    stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(7.0 if failure == "profile" else 8.0)
                    if failure == "profile":
                        coordinator._profile_path.set_value(str(root / "missing.json"))
                    else:
                        coordinator._baseline = None
                    self.assertTrue(coordinator._on_save())
                    self.assertEqual(220, coordinator._dialog.height)
                    await coordinator._planning_task
                    for _ in range(5):
                        await omni.kit.app.get_app().next_update_async()
                    dialog = coordinator._dialog
                    self.assertFalse(coordinator._preparing)
                    self.assertGreater(dialog.height, 220)
                    self.assertGreaterEqual(dialog.position_x, 0)
                    self.assertGreaterEqual(dialog.position_y, 0)
                    self.assertLessEqual(dialog.position_x + dialog.width, ui.Workspace.get_main_window_width())
                    self.assertLessEqual(dialog.position_y + dialog.height + 24, ui.Workspace.get_main_window_height())
                    footer = omni.kit.ui_test.find("Review Save//Frame/**/Button[*].identifier=='save_selected'").widget
                    self.assertGreater(footer.computed_height, 0)
                    self.assertLessEqual(
                        footer.screen_position_y + footer.computed_height, dialog.position_y + dialog.height
                    )
                finally:
                    coordinator.destroy()
                    for _ in range(3):
                        await omni.kit.app.get_app().next_update_async()
        self._temporary.cleanup()

    async def setUp(self) -> None:
        """Start a fresh stage on Kit's active event loop and clear prior commands."""
        super().setUp()
        # The Kit test app starts the UI extension before this suite. Release
        # its Save owner so each test can construct its own coordinator.
        handler = save_dispatch._save_handler
        owner = getattr(handler, "__self__", None)
        if isinstance(owner, SaveCoordinator):
            owner.destroy()
        omni.kit.undo.clear_history()
        self.context = omni.usd.get_context()
        await self.context.new_stage_async()
        await omni.kit.app.get_app().next_update_async()
        # Kit 110.4 may populate the new-stage template with scene prims.
        # These tests need a deterministic empty root for the legacy gate.
        self.context.get_stage().GetRootLayer().Clear()
        self.context.get_stage().GetSessionLayer().Clear()
        self.assertFalse(tuple(self.context.get_stage().TraverseAll()))

    async def tearDown(self) -> None:
        """Release the test stage and restore the host undo stack."""
        await self.context.new_stage_async()
        await omni.kit.app.get_app().next_update_async()
        omni.kit.undo.clear_history()
        super().tearDown()

    def _open_structured_asset(self) -> Path:
        """Build a minimal file-backed asset with base and physics layers.

        Returns:
            Temporary asset directory.
        """
        self._temporary = tempfile.TemporaryDirectory()
        root = Path(self._temporary.name)
        (root / "payloads" / "Physics").mkdir(parents=True)
        base = Usd.Stage.CreateNew(str(root / "payloads" / "base.usda"))
        base_prim = base.DefinePrim("/Robot", "Xform")
        base.SetDefaultPrim(base_prim)
        UsdPhysics.MassAPI.Apply(base_prim)
        base.GetRootLayer().Save()
        shared = Usd.Stage.CreateNew(str(root / "payloads" / "Physics" / "physics.usda"))
        shared_prim = shared.DefinePrim("/Robot", "Xform")
        shared.SetDefaultPrim(shared_prim)
        shared_prim.CreateAttribute("physics:mass", Sdf.ValueTypeNames.Float).Set(1.0)
        shared.GetRootLayer().Save()
        for label in ("physx", "mujoco"):
            engine = Usd.Stage.CreateNew(str(root / "payloads" / "Physics" / f"{label}.usda"))
            engine_prim = engine.DefinePrim("/Robot", "Xform")
            engine.SetDefaultPrim(engine_prim)
            engine.GetRootLayer().subLayerPaths.append("physics.usda")
            engine.GetRootLayer().Save()
        interface = Usd.Stage.CreateNew(str(root / "robot.usda"))
        prim = interface.DefinePrim("/Robot", "Xform")
        interface.SetDefaultPrim(prim)
        prim.GetReferences().AddReference("payloads/base.usda")
        variants = prim.GetVariantSets().AddVariantSet("Physics")
        for label, engine in (("PhysX", "physx"), ("MuJoCo", "mujoco")):
            variants.AddVariant(label)
            variants.SetVariantSelection(label)
            with variants.GetVariantEditContext():
                prim.GetPayloads().AddPayload(f"payloads/Physics/{engine}.usda")
        variants.SetVariantSelection("PhysX")
        interface.GetRootLayer().Save()
        self.context.open_stage(str(root / "robot.usda"))
        return root

    async def test_main_layer_confirmation_saves_file(self) -> None:
        """Confirming the main-layer popup persists the live root without a scope error."""
        self._open_structured_asset()
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            coordinator = SaveCoordinator()
        try:
            stage = self.context.get_stage()
            stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
            coordinator._show_main_scope()
            await omni.kit.app.get_app().next_update_async()
            coordinator._save_main_layer()
            self.assertIsNone(coordinator._main_confirm)
            self.assertFalse(stage.GetRootLayer().dirty)
            self.assertEqual(stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").default, 5.0)
            await omni.kit.app.get_app().next_update_async()
            self.assertFalse(self.context.has_pending_edit())

            physics = stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").GetPropertyStack()[-1].layer
            physics.GetAttributeAtPath("/Robot.physics:mass").default = 7.0
            stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(6.0)
            coordinator._save_main_layer()
            await omni.kit.app.get_app().next_update_async()
            self.assertTrue(physics.dirty)
            self.assertTrue(self.context.has_pending_edit())
            physics.Reload(force=True)
        finally:
            coordinator.destroy()
            self._temporary.cleanup()

    async def test_save_preference_switches_between_native_and_profile_review(self) -> None:
        """Direct mode delegates File Save; profile mode owns its review."""
        from isaacsim.asset.transformer.ui.save_preferences import AssetTransformerSavePreferences
        from omni.kit.window.preferences import get_page_list

        page = next(page for page in get_page_list() if isinstance(page, AssetTransformerSavePreferences))
        self.assertEqual(page._title, "Stage")
        self.assertEqual(sum(page._title == "Stage" for page in get_page_list()), 1)
        preferences_window = ui.Window("Save preferences test", width=800, height=700)
        with preferences_window.frame:
            page.build()
        root = self._open_structured_asset()
        settings = carb.settings.get_settings()
        previous = settings.get_as_string(SAVE_BEHAVIOR_SETTING)
        previous_profile = settings.get_as_string(DEFAULT_SAVE_PROFILE_SETTING)
        coordinator = SaveCoordinator()
        coordinator._yield_frame = lambda: asyncio.sleep(0)
        try:
            self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
            native_save = Mock()
            settings.set_string(SAVE_BEHAVIOR_SETTING, DIRECT_LAYER_SAVE)
            self.assertFalse(page._profile_row.visible)
            save_dispatch.dispatch_save(native_save)
            native_save.assert_called_once_with()
            self.assertIsNone(coordinator._dialog)
            self.assertIsNone(coordinator._planning_task)

            settings.set_string(SAVE_BEHAVIOR_SETTING, PROFILE_DRIVEN_SAVE)
            self.assertTrue(page._profile_row.visible)
            custom_profile = root / "default_save_profile.json"
            custom_profile.write_text(self._default_profile().to_json())
            settings.set_string(DEFAULT_SAVE_PROFILE_SETTING, str(custom_profile))
            save_dispatch.dispatch_save(native_save)
            await coordinator._planning_task
            self.assertEqual(coordinator._planned_profile_path, str(custom_profile))
            native_save.assert_called_once_with()
            self.assertIsNotNone(coordinator._dialog)
            self.assertTrue(coordinator._dialog.visible)
        finally:
            settings.set_string(SAVE_BEHAVIOR_SETTING, previous or PROFILE_DRIVEN_SAVE)
            settings.set_string(DEFAULT_SAVE_PROFILE_SETTING, previous_profile)
            preferences_window.destroy()
            coordinator.destroy()
            self._temporary.cleanup()

    async def test_supported_save_reopens_and_cleans_interface(self) -> None:
        """A selected mass default reaches its physics file and survives reopen."""
        root = self._open_structured_asset()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(4.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertTrue(any(plan.status == "ready" for plan in coordinator._plans))
                dialog = coordinator._dialog
                self.assertTrue(coordinator._on_save())
                self.assertIs(coordinator._dialog, dialog)
                coordinator._validate_selection()
                self.assertIsNone(coordinator._recovery)
                self.assertIsNone(coordinator._dialog, coordinator._status)
                saved_physics = Usd.Stage.Open(
                    Sdf.Layer.OpenAsAnonymous(str(root / "payloads" / "Physics" / "physics.usda"))
                )
                self.assertEqual(saved_physics.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 4.0)
                interface_disk = Sdf.Layer.OpenAsAnonymous(str(root / "robot.usda"))
                residual = interface_disk.GetAttributeAtPath("/Robot.physics:mass")
                self.assertTrue(residual is None or not residual.HasInfo("default"))
                self.context.open_stage(str(root / "robot.usda"))
                self.assertEqual(
                    self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(),
                    4.0,
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    def _default_profile(self) -> RuleProfile:
        """Load the built-in JSON profile without an extension manager.

        Returns:
            Built-in rule profile.
        """
        import json

        repo = Path(__file__).resolve().parents[6]
        path = repo / "isaacsim.asset.transformer.rules" / "data" / "isaacsim_structure.json"
        return RuleProfile.from_dict(json.loads(path.read_text()))

    async def test_override_reset_and_cancel_leave_files_unchanged(self) -> None:
        """Per-field destination choices remain reversible until Save commits."""
        root = self._open_structured_asset()
        before = (root / "robot.usda").read_bytes()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                plan = next(plan for plan in coordinator._plans if plan.status == "ready")
                structure = (
                    __import__("isaacsim.asset.transformer.authoring.structure", fromlist=["AssetStructureDetector"])
                    .AssetStructureDetector()
                    .inspect(self.context.get_stage(), "/Robot")
                )
                alternative = next(
                    identifier
                    for identifier in structure.engine_layer_identifiers
                    if identifier.endswith("physx.usda") and identifier != plan.target_layer_identifier
                )
                recommended = coordinator._field_previews[plan.delta.id]
                self.assertEqual(recommended.source_baseline_text, "(no local opinion)")
                self.assertIn("5.0", recommended.source_current_text)
                self.assertEqual(recommended.source_proposed_text, "(no local opinion)")
                self.assertIn("1.0", recommended.destination_baseline_text)
                self.assertIn("1.0", recommended.destination_current_text)
                self.assertIn("5.0", recommended.destination_proposed_text)
                self.assertEqual(recommended.destination_primary_current_text, "1.0")
                self.assertEqual(recommended.destination_primary_proposed_text, "5.0")
                self.assertTrue(recommended.destination_primary_default_changed)
                coordinator._choose_destination(plan, alternative)
                self.assertEqual(coordinator._overrides.get(plan.delta.id), alternative)
                alternate_preview = coordinator._field_previews[plan.delta.id]
                self.assertEqual(alternate_preview.destination_layer_identifier, alternative)
                self.assertEqual(alternate_preview.destination_current_text, "(no local opinion)")
                self.assertIn("5.0", alternate_preview.destination_proposed_text)
                self.assertEqual(alternate_preview.destination_primary_proposed_text, "5.0")
                coordinator._reset_destination(plan)
                self.assertNotIn(plan.delta.id, coordinator._overrides)
                self.assertEqual(coordinator._field_previews[plan.delta.id].destination_primary_current_text, "1.0")
                coordinator._cancel()
                self.assertEqual((root / "robot.usda").read_bytes(), before)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_older_loaded_core_keeps_review_open_without_saving(self) -> None:
        """A hot-reloaded UI reports restart-required without touching the open stage."""
        root = self._open_structured_asset()
        source_path = root / "robot.usda"
        destination_path = root / "payloads" / "Physics" / "physics.usda"
        source_bytes = source_path.read_bytes()
        destination_bytes = destination_path.read_bytes()
        stage = self.context.get_stage()

        def legacy_planner(stage: Usd.Stage, baseline: object, deltas: object, profile: RuleProfile) -> None:
            """Represent the older loaded core signature without accepting new callbacks.

            Args:
                stage: Open stage.
                baseline: Captured before-image.
                deltas: Authored changes.
                profile: Selected routing profile.

            Returns:
                No result; invoking this function fails the test.
            """
            raise AssertionError("The incompatible planner must never run")

        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
            patch("isaacsim.asset.transformer.ui.save_review.iter_targeted_save_plans", legacy_planner),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertIsNotNone(coordinator._dialog)
                self.assertTrue(coordinator._dialog.visible)
                self.assertIn("older version loaded", coordinator._status)
                self.assertIn("No files were saved", coordinator._status)
                self.assertFalse(coordinator._plans)
                self.assertEqual(source_path.read_bytes(), source_bytes)
                self.assertEqual(destination_path.read_bytes(), destination_bytes)
                self.assertEqual(stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 5.0)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_inactive_profile_destination_saves_without_switching_variant(self) -> None:
        """Save through the real coordinator while the physics variants are off."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        prim = stage.GetPrimAtPath("/Robot")
        prim.GetVariantSet("Physics").ClearVariantSelection()
        stage.GetRootLayer().Save()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim.GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                plan = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                self.assertEqual(plan.status, "ready", plan.reason)
                coordinator._show_picker(plan)
                self.assertEqual(coordinator._picker_selected_identifier, plan.target_layer_identifier)
                coordinator._close_picker()
                coordinator._validate_selection()
                self.assertIsNone(coordinator._dialog, coordinator._status)
                self.assertIsNone(coordinator._recovery)
                self.assertEqual(prim.GetVariantSet("Physics").GetVariantSelection(), "")
                destination = Sdf.Layer.OpenAsAnonymous(str(root / "payloads/Physics/physics.usda"))
                self.assertEqual(destination.GetAttributeAtPath("/Robot.physics:mass").default, 5.0)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_recommended_inactive_destination_is_selectable(self) -> None:
        """The picker keeps a validated profile destination available while inactive."""
        from dataclasses import replace

        self._open_structured_asset()
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                plan = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                coordinator._show_picker(plan)
                sites = tuple(
                    (
                        replace(site, state="inactive", editable=False, spec_prim_path="")
                        if site.layer_identifier == plan.target_layer_identifier
                        else site
                    )
                    for site in coordinator._picker_sites
                )
                coordinator._destination_sites_cache.clear()
                with patch("isaacsim.asset.transformer.ui.save_review.discover_destination_sites", return_value=sites):
                    coordinator._show_picker(plan)
                self.assertEqual(coordinator._picker_selected_identifier, plan.target_layer_identifier)
                recommended = next(
                    site for site in coordinator._picker_sites if site.layer_identifier == plan.target_layer_identifier
                )
                self.assertTrue(recommended.editable)
                self.assertEqual(recommended.state, "recommended")
                self.assertEqual(recommended.spec_prim_path, "/Robot")
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_deferred_filter_hides_rows_without_changing_selection(self) -> None:
        """Needs attention is hidden by default and toggles without losing selection."""
        self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim = self.context.get_stage().GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.CreateAttribute("robotNote", Sdf.ValueTypeNames.String).Set("pending")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertFalse(coordinator._show_needs_attention.get_value_as_bool())
                attention_count = sum(plan.status != "ready" for plan in coordinator._plans)
                self.assertGreater(attention_count, 0)
                original_plans = coordinator._plans
                selected = tuple(key for key, model in coordinator._selection.items() if model.get_value_as_bool())

                for _attempt in range(8):
                    if coordinator._tree_model is not None:
                        break
                    await omni.kit.app.get_app().next_update_async()
                self.assertIsNotNone(coordinator._tree_model)
                pending = [coordinator._dialog.frame]
                identifiers = set()
                labels = []
                while pending:
                    widget = pending.pop()
                    if widget is None:
                        continue
                    identifiers.add(widget.identifier)
                    if isinstance(widget, ui.Label):
                        labels.append(widget.text)
                    pending.extend(ui.Inspector.get_children(widget))
                self.assertIn("save_show_needs_attention", identifiers)
                self.assertIn(f"Needs attention ({attention_count})", labels)
                self.assertNotIn("save_restore_omitted", identifiers)
                self.assertFalse(any(item.plan.status != "ready" for item in coordinator._tree_model.leaves.values()))
                coordinator._show_needs_attention.set_value(True)
                await omni.kit.app.get_app().next_update_async()
                self.assertTrue(any(item.plan.status != "ready" for item in coordinator._tree_model.leaves.values()))
                coordinator._show_needs_attention.set_value(False)
                await omni.kit.app.get_app().next_update_async()
                self.assertFalse(any(item.plan.status != "ready" for item in coordinator._tree_model.leaves.values()))
                self.assertIs(coordinator._plans, original_plans)
                self.assertEqual(
                    tuple(key for key, model in coordinator._selection.items() if model.get_value_as_bool()),
                    selected,
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_needs_attention_toggle_is_absent_when_count_is_zero(self) -> None:
        """A clean review omits the flag toggle but keeps Restore suggestions."""
        self._open_structured_asset()
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            coordinator = SaveCoordinator()
            try:
                coordinator._override_omitted.add("test-hidden-override")
                coordinator._open_dialog()
                for _attempt in range(3):
                    await omni.kit.app.get_app().next_update_async()
                pending = [coordinator._dialog.frame]
                found = {}
                while pending:
                    widget = pending.pop()
                    if widget is None:
                        continue
                    if widget.identifier:
                        found[widget.identifier] = widget
                    pending.extend(ui.Inspector.get_children(widget))
                self.assertNotIn("save_show_needs_attention", found)
                self.assertIn("save_restore_omitted", found)
                self.assertTrue(found["save_restore_omitted"].enabled)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_needs_attention_rejects_external_layer_revision(self) -> None:
        """A pending unsupported edit stays dirty if its file changes after review."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                source = stage.GetRootLayer()
                stage.SetEditTarget(source)
                prim = stage.GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.CreateAttribute("robotNote", Sdf.ValueTypeNames.String).Set("pending")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertTrue(
                    any(plan.status != "ready" for plan in coordinator._plans),
                    f"status={coordinator._status!r} plans={coordinator._plans!r}",
                )
                self.assertIn(source.identifier, coordinator._attention_revisions)
                path = root / "robot.usda"
                path.write_bytes(path.read_bytes() + b"\n# external edit\n")

                coordinator._plans = tuple(plan for plan in coordinator._plans if plan.status != "ready")
                failures = coordinator._save_attention_layers()

                self.assertTrue(any("changed on storage since review" in failure for failure in failures))
                self.assertIn(b"# external edit", path.read_bytes())
                self.assertTrue(source.dirty)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_selected_profile_path_browse_and_replan(self) -> None:
        """The visible built-in path and browsed JSON become the reviewed profile."""
        root = self._open_structured_asset()
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                built_in = Path(coordinator._profile_path.get_value_as_string())
                self.assertTrue(built_in.is_file())
                self.assertEqual(built_in.name, "isaacsim_structure.json")
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertEqual(coordinator._planned_profile_path, str(built_in))
                custom = root / "alternate_profile.json"
                custom.write_text(self._default_profile().to_json())
                with patch("isaacsim.asset.transformer.ui.save_review.FilePickerDialog") as picker_type:
                    coordinator._browse_profile()
                    self.assertIsNotNone(coordinator._profile_picker)
                    picker_type.assert_called_once()
                    item_filter = picker_type.call_args.kwargs["item_filter_fn"]
                    self.assertTrue(item_filter(SimpleNamespace(is_folder=True, path=str(root))))
                    self.assertTrue(item_filter(SimpleNamespace(is_folder=False, path=str(custom))))
                    self.assertFalse(item_filter(SimpleNamespace(is_folder=False, path="other.txt")))
                    picker = picker_type.return_value
                    for _attempt in range(8):
                        await omni.kit.app.get_app().next_update_async()
                        if picker.set_filename.called:
                            break
                    picker.set_current_directory.assert_called_with(str(built_in.parent) + os.sep)
                    picker.set_filename.assert_called_with(built_in.name)
                    coordinator._close_profile_picker()
                self.assertEqual(coordinator._profile_path.get_value_as_string(), str(built_in))
                coordinator._on_profile_picked(custom.name, str(root))
                await coordinator._planning_task
                self.assertEqual(coordinator._profile_path.get_value_as_string(), str(custom))
                self.assertEqual(coordinator._planned_profile_path, str(custom))
                self.assertTrue(any(plan.status == "ready" for plan in coordinator._plans))
                coordinator._profile_path.set_value(str(root / "missing.json"))
                coordinator._validate_selection()
                self.assertIn("Selected profile path changed", coordinator._status)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    def test_partial_save_keeps_review_until_success(self) -> None:
        """A failed file remains actionable while a later successful retry closes review."""
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            coordinator = SaveCoordinator()
            try:
                coordinator._open_dialog()
                recovery = object()
                coordinator._finish_save_result(
                    SimpleNamespace(
                        persisted=("base.usda",), failed=("physics.usda",), recovery=recovery, checkpoint=None
                    )
                )
                self.assertIsNotNone(coordinator._dialog)
                self.assertIs(coordinator._recovery, recovery)
                self.assertIn("pending", coordinator._status)
                coordinator._finish_save_result(
                    SimpleNamespace(persisted=("physics.usda",), failed=(), recovery=None, checkpoint=None)
                )
                self.assertIsNone(coordinator._dialog)
                self.assertIsNone(coordinator._recovery)
            finally:
                coordinator.destroy()

    async def test_kit_confirm_save_waits_for_review_and_successful_native_completion(self) -> None:
        """The real unsaved-stage Save branch defers its transition until both saves succeed."""
        from omni.kit.window.file import file_window

        root = self._open_structured_asset()
        stage = self.context.get_stage()
        stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
        self.context.set_pending_edit(True)
        continued = Mock()
        with (
            patch.object(file_window.FileUtils, "save", autospec=True) as native,
            patch.object(file_window.FileUtils, "save_layers", autospec=True) as quiet_save,
            patch.object(file_window, "Prompt") as prompt,
            patch.object(file_window._file_util_instance, "_settings") as file_settings,
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            file_settings.get.side_effect = lambda key: (
                False if key == file_window.IGNORE_UNSAVED_STAGE else carb.settings.get_settings().get(key)
            )
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                file_window.prompt_if_unsaved_stage(continued)
                prompt.call_args.args[3][0]()
                await coordinator._planning_task
                self.assertTrue(coordinator._dialog.visible)
                native.assert_not_called()
                continued.assert_not_called()
                coordinator._cancel()
                native.assert_not_called()
                continued.assert_not_called()

                file_window.prompt_if_unsaved_stage(continued)
                prompt.call_args.args[3][0]()
                await coordinator._planning_task
                first = next(
                    coordinator._selection[plan.delta.id] for plan in coordinator._plans if plan.status == "ready"
                )
                first.set_value(False)
                coordinator._validate_selection()
                self.assertIn("Select all ready edits", coordinator._status)
                native.assert_not_called()
                first.set_value(True)
                coordinator._validate_selection()
                self.assertIsNone(coordinator._dialog, coordinator._status)
                physics = Sdf.Layer.OpenAsAnonymous(str(root / "payloads/Physics/physics.usda"))
                self.assertEqual(physics.GetAttributeAtPath("/Robot.physics:mass").default, 5.0)
                native.assert_not_called()
                quiet_save.assert_called_once()
                completed = quiet_save.call_args.args[3]
                completed(False, "write failed")
                continued.assert_not_called()
                completed(True, "")
                continued.assert_called_once_with(True, "")
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_reviewed_transition_finishes_without_second_layer_prompt(self) -> None:
        """A real Kit remainder save persists scene edits without reopening its layer confirmation."""
        from omni.kit.window.file import file_window

        root = self._open_structured_asset()
        stage = self.context.get_stage()
        stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
        stage.DefinePrim("/Scene", "Xform").CreateAttribute("note", Sdf.ValueTypeNames.String).Set("keep scene edit")
        continued = Mock()
        with (
            patch.object(file_window._file_util_instance.ui_handler, "save_root_and_sublayers") as confirmation,
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                file_window.save(continued)
                await coordinator._planning_task
                await self._click_review_save(coordinator)
                for _ in range(60):
                    await omni.kit.app.get_app().next_update_async()
                    if continued.called:
                        break
                self.assertIsNone(coordinator._dialog, coordinator._status)
                continued.assert_called_once_with(True, "")
                confirmation.assert_not_called()
                saved = Sdf.Layer.OpenAsAnonymous(str(root / "robot.usda"))
                self.assertEqual(saved.GetAttributeAtPath("/Scene.note").default, "keep scene edit")
                physics = Sdf.Layer.OpenAsAnonymous(str(root / "payloads/Physics/physics.usda"))
                self.assertEqual(physics.GetAttributeAtPath("/Robot.physics:mass").default, 5.0)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def _click_review_save(self, coordinator: SaveCoordinator) -> None:
        """Deliver a pointer click to the rendered modal Save control."""
        coordinator._dialog.height = 600
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        button = None
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()
            pending = [coordinator._dialog.frame]
            while pending:
                widget = pending.pop()
                if widget.identifier == "save_selected":
                    button = widget
                    break
                pending.extend(ui.Inspector.get_children(widget))
            if button is not None and button.computed_content_width > 0:
                break
        self.assertIsNotNone(button)
        self.assertTrue(button.enabled, coordinator._status)
        point = omni.kit.ui_test.vec2.Vec2(
            button.screen_position_x + button.computed_content_width / 2,
            button.screen_position_y + button.computed_content_height / 2,
        )
        await omni.kit.ui_test.input.emulate_mouse_move_and_click(point, human_delay_speed=1)
        await omni.kit.app.get_app().next_update_async()

    async def test_new_close_and_quit_confirm_save_use_layered_review(self) -> None:
        """Each real context-flushing entry point opens review, and Cancel preserves the stage."""
        from omni.kit.window.file import file_window

        self._open_structured_asset()
        stage = self.context.get_stage()
        stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
        self.context.set_pending_edit(True)
        files = file_window._file_util_instance
        with (
            patch.object(file_window.FileUtils, "save", autospec=True) as native,
            patch.object(file_window, "Prompt") as prompt,
            patch.object(files, "_app") as app,
            patch.object(files, "_settings") as file_settings,
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            file_settings.get.side_effect = lambda key: (
                False
                if key in {file_window.IGNORE_UNSAVED_STAGE, file_window.IGNORE_UNSAVED_ON_EXIT_PATH}
                else carb.settings.get_settings().get(key)
            )
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                for operation in (files.new, lambda: files.close(Mock()), lambda: files._on_post_quit(None)):
                    operation()
                    prompt.call_args.args[3][0]()
                    await coordinator._planning_task
                    self.assertTrue(coordinator._dialog.visible)
                    self.assertTrue(coordinator._save_before_transition)
                    native.assert_not_called()
                    coordinator._cancel()
                    self.assertIs(self.context.get_stage(), stage)
                    native.assert_not_called()
                app.try_cancel_shutdown.assert_called_once()
            finally:
                coordinator.destroy()
                files._shutdown_prompt = None
                self._temporary.cleanup()

    async def test_kit_save_failure_and_stage_change_do_not_resume_transition(self) -> None:
        """Conflicts keep the review open; replacing its stage invalidates a pending continuation."""
        from omni.kit.window.file import file_window

        self._open_structured_asset()
        self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
        continued = Mock()
        with (
            patch.object(file_window.FileUtils, "save", autospec=True) as native,
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                file_window.save(continued)
                await coordinator._planning_task
                pending_native = coordinator._native_save
                with patch(
                    "isaacsim.asset.transformer.ui.save_review.validate_targeted_save",
                    side_effect=ValueError("changed on storage"),
                ):
                    coordinator._validate_selection()
                self.assertTrue(coordinator._dialog.visible)
                self.assertIn("changed on storage", coordinator._status)
                native.assert_not_called()
                continued.assert_not_called()
                coordinator._cancel()
                file_window.save(continued)
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(6.0)
                self.assertIsNone(coordinator._native_save)
                self.assertFalse(coordinator._save_before_transition)
                native.assert_not_called()
                await self.context.new_stage_async()
                pending_native()
                native.assert_not_called()
                continued.assert_not_called()
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_attention_only_save_closes_review_after_persistence(self) -> None:
        """Saving unresolved edits on their authored layer closes the successful review."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                stage.GetPrimAtPath("/Robot").CreateAttribute("externalAsset", Sdf.ValueTypeNames.Asset).Set(
                    Sdf.AssetPath("other.usd")
                )
                coordinator._on_save()
                await coordinator._planning_task
                self.assertTrue(coordinator._plans)
                self.assertTrue(all(plan.status != "ready" for plan in coordinator._plans))
                dialog = coordinator._dialog
                coordinator._validate_selection()
                self.assertIsNone(coordinator._dialog, coordinator._status)
                self.assertFalse(dialog.visible)
                saved = Sdf.Layer.OpenAsAnonymous(str(root / "robot.usda"))
                self.assertEqual(saved.GetAttributeAtPath("/Robot.externalAsset").default, Sdf.AssetPath("other.usd"))
                self.assertFalse(stage.GetRootLayer().dirty)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_source_cleanup_and_attention_save_share_updated_revision(self) -> None:
        """Our cleanup write must not look like an external conflict to pending edits."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(3.0)
        stage.GetRootLayer().Save()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                stage.GetPrimAtPath("/Robot").SetCustomDataByKey("externalAsset", Sdf.AssetPath("other.usd"))
                coordinator._on_save()
                await coordinator._planning_task
                self.assertTrue(any(plan.status != "ready" for plan in coordinator._plans))
                coordinator._validate_selection()
                self.assertIsNone(coordinator._dialog, coordinator._status)
                source = Sdf.Layer.OpenAsAnonymous(str(root / "robot.usda"))
                physics = Sdf.Layer.OpenAsAnonymous(str(root / "payloads/Physics/physics.usda"))
                self.assertEqual(source.GetPrimAtPath("/Robot").customData["externalAsset"], Sdf.AssetPath("other.usd"))
                self.assertIsNone(source.GetAttributeAtPath("/Robot.physics:mass"))
                self.assertEqual(physics.GetAttributeAtPath("/Robot.physics:mass").default, 5.0)
                self.assertFalse(any(layer.dirty for layer in stage.GetUsedLayers() if not layer.anonymous))
                self.assertFalse(self.context.has_pending_edit())
                self.assertFalse(stage.GetRootLayer().dirty)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_compact_save_rows_share_one_selected_detail(self) -> None:
        """Dense field rows keep exact opinions in one selected detail pane."""
        self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim = self.context.get_stage().GetPrimAtPath("/Robot")
                mass = UsdPhysics.MassAPI(prim)
                mass.GetMassAttr().Set(5.0)
                mass.CreateDensityAttr().Set(9.0)
                mass.CreateCenterOfMassAttr().Set(Gf.Vec3f(1.0, 2.0, 3.0))
                mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(2.0, 3.0, 4.0))
                mass.CreatePrincipalAxesAttr().Set(Gf.Quatf(1.0))
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                ready = tuple(plan for plan in coordinator._plans if plan.status == "ready")
                self.assertGreaterEqual(len(ready), 5)
                await omni.kit.app.get_app().next_update_async()
                await omni.kit.app.get_app().next_update_async()

                def widgets() -> dict[str, ui.Widget]:
                    """Index constructed Save widgets by stable identifier.

                    Returns:
                        Save widget identifier mapping.
                    """
                    pending = [coordinator._dialog.frame]
                    found = {}
                    while pending:
                        widget = pending.pop()
                        if widget is None:
                            continue
                        if widget.identifier:
                            found[widget.identifier] = widget
                        pending.extend(ui.Inspector.get_children(widget))
                    return found

                first = ready[0]
                second = ready[1]
                first_digest = hashlib.sha256(first.delta.id.encode()).hexdigest()[:12]
                second_digest = hashlib.sha256(second.delta.id.encode()).hexdigest()[:12]
                built = widgets()
                first_digest = hashlib.sha256(ready[0].delta.id.encode()).hexdigest()[:12]
                for _attempt in range(8):
                    if "save_include_" + first_digest in built:
                        break
                    await omni.kit.app.get_app().next_update_async()
                    built = widgets()
                self.assertIn("save_table", built)
                self.assertIn("save_detail_panel", built)
                browse = built["save_browse_profile"]
                frame = coordinator._dialog.frame
                self.assertGreater(browse.computed_width, 0)
                self.assertGreaterEqual(browse.screen_position_x, frame.screen_position_x)
                self.assertLessEqual(
                    browse.screen_position_x + browse.computed_width,
                    frame.screen_position_x + frame.computed_width + 1,
                )
                branch = coordinator._tree_model.branches["/Robot"]
                self.assertTrue(branch.children, "Tree model must contain authored leaves")
                self.assertTrue(
                    coordinator._tree.is_expanded(branch),
                    f"Tree expansion failed: root_expanded={coordinator._tree.root_expanded!r}",
                )
                self.assertIn("save_include_" + first_digest, built, sorted(built))
                self.assertTrue(built["save_include_" + first_digest].enabled)
                self.assertTrue(coordinator._selection[first.delta.id].get_value_as_bool())
                self.assertTrue(built["save_detail_panel"].collapsed)
                self.assertFalse(coordinator._detail_expanded)
                self.assertIn("save_row_" + first_digest, built, sorted(built))
                self.assertIn("save_row_" + second_digest, built, sorted(built))
                self.assertEqual(coordinator._tree_model.get_item_value_model_count(branch.children[0]), 4)
                self.assertIn("save_choose_" + first_digest, built)
                self.assertIn("save_target_" + first_digest, built)
                self.assertEqual(
                    built["save_target_" + first_digest].text,
                    coordinator._display_layer_path(first.target_layer_identifier),
                )
                self.assertEqual(built["save_suggested_" + first_digest].text, "(suggested)")
                self.assertIn(first.target_layer_identifier, built["save_target_" + first_digest].tooltip)
                alternate = self.context.get_stage().GetRootLayer().identifier
                self.assertNotEqual(alternate, first.target_layer_identifier)
                coordinator._overrides[first.delta.id] = alternate
                coordinator._refresh_review_rows((first.delta.id,))
                await omni.kit.app.get_app().next_update_async()
                built = widgets()
                self.assertEqual(built["save_target_" + first_digest].text, coordinator._display_layer_path(alternate))
                self.assertNotIn("save_suggested_" + first_digest, built)
                self.assertIn("save_choose_" + first_digest, built)
                self.assertLessEqual(built["save_row_" + first_digest].computed_height, 36)
                self.assertLessEqual(built["save_row_" + second_digest].computed_height, 36)
                for digest in (first_digest, second_digest):
                    row = built["save_row_" + digest]
                    checkbox = built["save_include_" + digest]
                    row_center = row.screen_position_y + row.computed_height / 2
                    checkbox_center = checkbox.screen_position_y + checkbox.computed_height / 2
                    self.assertLessEqual(abs(row_center - checkbox_center), 2)
                built["save_detail_panel"].collapsed = False
                await omni.kit.app.get_app().next_update_async()
                built = widgets()
                self.assertTrue(coordinator._detail_expanded)
                self.assertIn("save_source_values_" + first_digest, built)
                self.assertIn("save_destination_values_" + first_digest, built)
                self.assertNotIn("save_source_values_" + second_digest, built)
                original_selection = tuple(
                    key for key, model in coordinator._selection.items() if model.get_value_as_bool()
                )
                built["save_row_" + second_digest].call_mouse_pressed_fn(0, 0, 0, 0)
                await omni.kit.app.get_app().next_update_async()
                built = widgets()
                self.assertFalse(built["save_detail_panel"].collapsed)
                self.assertIn("save_source_values_" + second_digest, built)
                self.assertIn("save_destination_values_" + second_digest, built)
                self.assertNotIn("save_source_values_" + first_digest, built)
                self.assertEqual(coordinator._selected_plan_id, second.delta.id)
                self.assertEqual(
                    tuple(key for key, model in coordinator._selection.items() if model.get_value_as_bool()),
                    original_selection,
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_save_drive_labels_keep_instance_and_authored_name(self) -> None:
        """Drive labels retain their instance; authored names and raw tooltips win."""
        stage = self.context.get_stage()
        prim = stage.DefinePrim("/Joint", "PhysicsRevoluteJoint")
        angular = UsdPhysics.DriveAPI.Apply(prim, "angular")
        UsdPhysics.DriveAPI.Apply(prim, "linear")
        damping = angular.GetDampingAttr()
        raw_name = damping.GetName()
        self.assertIn("__INSTANCE_NAME__", prim.GetPrimDefinition().GetSchemaPropertySpec(raw_name).name)
        coincidental = prim.CreateAttribute("custom:angular:value", Sdf.ValueTypeNames.Float)
        self.assertEqual(property_label(prim, coincidental.GetName()), "Value")
        plan = SimpleNamespace(
            property_name=raw_name,
            composed_prim_path="/Joint",
            delta=SimpleNamespace(field="attributeSpec", spec_path=f"/Joint.{raw_name}"),
        )
        with patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None):
            coordinator = SaveCoordinator()
            try:
                coordinator._stage = stage
                self.assertEqual(coordinator._field_label(plan), "Damping (Angular)")
                linear_plan = SimpleNamespace(
                    property_name="drive:linear:physics:damping",
                    composed_prim_path="/Joint",
                    delta=plan.delta,
                )
                self.assertEqual(coordinator._field_label(linear_plan), "Damping (Linear)")
                damping.SetDisplayName("Joint resistance")
                self.assertEqual(coordinator._field_label(plan), "Joint resistance")
                damping.SetDisplayName(raw_name)
                self.assertEqual(coordinator._field_label(plan), raw_name)
                custom = prim.CreateAttribute("custom:raw", Sdf.ValueTypeNames.Float)
                custom_plan = SimpleNamespace(
                    property_name=custom.GetName(), composed_prim_path="/Joint", delta=plan.delta
                )
                self.assertEqual(coordinator._field_label(custom_plan), "Raw")
                self.assertEqual(raw_name, "drive:angular:physics:damping")
            finally:
                coordinator.destroy()

    async def test_shared_property_labels_cover_schema_transform_custom_and_collisions(self) -> None:
        """Both views use composed and native-style names without hiding raw keys."""
        stage = self.context.get_stage()
        prim = stage.DefinePrim("/Robot", "Xform")
        mass = UsdPhysics.MassAPI.Apply(prim).GetMassAttr()
        translate = UsdGeom.Xformable(prim).AddTranslateOp().GetAttr()
        custom = prim.CreateAttribute("custom:gainRate", Sdf.ValueTypeNames.Float)
        other = prim.CreateAttribute("control:gainRate", Sdf.ValueTypeNames.Float)
        named = prim.CreateAttribute("custom:exactName", Sdf.ValueTypeNames.Float)
        named.SetDisplayName("Exact operator label")
        self.assertEqual(property_label(prim, mass.GetName()), "Mass")
        self.assertEqual(property_label(prim, translate.GetName()), "Translate")
        self.assertEqual(property_label(prim, custom.GetName()), "Gain Rate")
        self.assertEqual(property_label(prim, named.GetName()), "Exact operator label")
        labels = property_labels(prim, (mass.GetName(), translate.GetName(), custom.GetName(), other.GetName()))
        self.assertEqual(labels[custom.GetName()], "Gain Rate (Custom)")
        self.assertEqual(labels[other.GetName()], "Gain Rate (Control)")
        self.assertNotEqual(labels[custom.GetName()], labels[other.GetName()])

    async def test_save_tree_groups_nested_prims_and_keeps_expansion_on_override(self) -> None:
        """Native prim branches show display names and preserve disclosure during row updates."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                arm = stage.DefinePrim("/Robot/Arm", "Xform")
                named = arm.CreateAttribute("custom:named", Sdf.ValueTypeNames.Float)
                named.Set(3.0)
                named.SetDisplayName("Friendly arm value")
                arm.CreateAttribute("custom:raw", Sdf.ValueTypeNames.Float).Set(4.0)
                joint = stage.DefinePrim("/Robot/Arm/Joint", "Xform")
                joint.CreateAttribute("custom:joint", Sdf.ValueTypeNames.Float).Set(6.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                await omni.kit.app.get_app().next_update_async()
                await omni.kit.app.get_app().next_update_async()
                named_plan = next(
                    plan
                    for plan in coordinator._plans
                    if plan.composed_prim_path == "/Robot/Arm" and plan.property_name == "custom:named"
                )
                raw_plan = next(
                    plan
                    for plan in coordinator._plans
                    if plan.composed_prim_path == "/Robot/Arm" and plan.property_name == "custom:raw"
                )
                self.assertEqual(named_plan.status, "ready", named_plan.reason)
                for _attempt in range(8):
                    if coordinator._tree_model is not None:
                        break
                    await omni.kit.app.get_app().next_update_async()
                model = coordinator._tree_model
                self.assertIsNotNone(model, coordinator._status)
                self.assertIn("/Robot", model.branches)
                self.assertIn("/Robot/Arm", model.branches)
                self.assertIn("/Robot/Arm/Joint", model.branches)
                joint_plan = next(
                    plan
                    for plan in coordinator._plans
                    if plan.composed_prim_path == "/Robot/Arm/Joint" and plan.property_name == "custom:joint"
                )
                self.assertEqual(model.leaves[named_plan.delta.id].label, "Friendly arm value")
                self.assertEqual(model.leaves[raw_plan.delta.id].label, "Raw")
                tree = coordinator._tree
                arm_branch = model.branches["/Robot/Arm"]
                for _attempt in range(8):
                    if tree.is_expanded(arm_branch):
                        break
                    await omni.kit.app.get_app().next_update_async()
                self.assertTrue(tree.is_expanded(arm_branch))
                joint_branch = model.branches["/Robot/Arm/Joint"]
                coordinator._set_tree_branch_expanded(joint_branch, True)

                def widgets() -> dict[str, ui.Widget]:
                    """Return rendered widgets by stable identifier.

                    Returns:
                        Rendered widget mapping.
                    """
                    found = {}
                    pending = [coordinator._dialog.frame]
                    while pending:
                        widget = pending.pop()
                        if widget is None:
                            continue
                        if widget.identifier:
                            found[widget.identifier] = widget
                        pending.extend(ui.Inspector.get_children(widget))
                    return found

                paths = ("/Robot", "/Robot/Arm", "/Robot/Arm/Joint")
                branch_ids = tuple("save_prim_" + hashlib.sha256(path.encode()).hexdigest()[:12] for path in paths)
                joint_digest = hashlib.sha256(joint_plan.delta.id.encode()).hexdigest()[:12]
                for _attempt in range(8):
                    built = widgets()
                    if (
                        all(identifier in built for identifier in branch_ids)
                        and "save_property_" + joint_digest in built
                    ):
                        break
                    await omni.kit.app.get_app().next_update_async()
                self.assertTrue(all(identifier in built for identifier in branch_ids), sorted(built))
                self.assertIn("save_property_" + joint_digest, built)
                indent_ids = tuple(
                    "save_indent_prim_" + hashlib.sha256(path.encode()).hexdigest()[:12] for path in paths
                )
                indent_ids += ("save_indent_property_" + joint_digest,)
                self.assertTrue(all(identifier in built for identifier in indent_ids), sorted(built))
                indents = [built[identifier].computed_width for identifier in indent_ids]
                self.assertTrue(all(left < right for left, right in zip(indents, indents[1:])), indents)
                root_digest = hashlib.sha256(paths[0].encode()).hexdigest()[:12]
                self.assertIn("save_branch_background_" + root_digest, built)
                for path in paths:
                    digest = hashlib.sha256(path.encode()).hexdigest()[:12]
                    self.assertIn("save_branch_background_" + digest, built)
                    self.assertFalse(built["save_branch_vertical_" + digest].visible, path)
                    self.assertGreaterEqual(built["save_branch_background_" + digest].computed_width, 9, path)
                    self.assertGreaterEqual(built["save_branch_background_" + digest].computed_height, 9, path)
                for _attempt in range(8):
                    built = widgets()
                    center_errors = []
                    for path in paths:
                        digest = hashlib.sha256(path.encode()).hexdigest()[:12]
                        branch_row = built["save_branch_row_" + digest]
                        horizontal = built["save_branch_background_" + digest]
                        center_errors.append(
                            abs(
                                (horizontal.screen_position_y + horizontal.computed_height / 2)
                                - (branch_row.screen_position_y + branch_row.computed_height / 2)
                            )
                        )
                    if max(center_errors) <= 2:
                        break
                    await omni.kit.app.get_app().next_update_async()
                self.assertLessEqual(max(center_errors), 2, center_errors)
                self.assertIn("save_caret_gutter_" + joint_digest, built)
                self.assertIn("save_caret_" + joint_digest, built)
                gutter = built["save_caret_gutter_" + joint_digest]
                caret = built["save_caret_" + joint_digest]
                chooser = built["save_choose_" + joint_digest]
                self.assertGreater(gutter.computed_width, 0)
                self.assertGreater(caret.computed_width, 0)
                self.assertGreaterEqual(caret.screen_position_x, chooser.screen_position_x)
                self.assertLessEqual(
                    caret.screen_position_x + caret.computed_width,
                    chooser.screen_position_x + chooser.computed_width,
                )
                self.assertLessEqual(
                    abs(
                        (caret.screen_position_y + caret.computed_height / 2)
                        - (chooser.screen_position_y + chooser.computed_height / 2)
                    ),
                    2,
                )
                coordinator._select_review_plan(raw_plan.delta.id)
                self.assertIs(coordinator._tree, tree)
                arm_digest = hashlib.sha256("/Robot/Arm".encode()).hexdigest()[:12]
                built["save_expand_" + arm_digest].call_clicked_fn()
                self.assertFalse(tree.is_expanded(arm_branch))
                await omni.kit.app.get_app().next_update_async()
                self.assertTrue(widgets()["save_branch_vertical_" + arm_digest].visible)
                coordinator._choose_destination(named_plan, str(root / "robot.usda"))
                self.assertIs(coordinator._tree, tree)
                self.assertFalse(tree.is_expanded(arm_branch))
                widgets()["save_expand_" + arm_digest].call_clicked_fn()
                self.assertTrue(tree.is_expanded(arm_branch))
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_picker_shows_reachable_layers_once_with_distinct_paths(self) -> None:
        """Save To includes base, interface, variants, and colliding file names."""
        root = self._open_structured_asset()
        geometry = root / "payloads" / "geometry"
        geometry.mkdir()
        extra = Usd.Stage.CreateNew(str(geometry / "base.usda"))
        extra.SetDefaultPrim(extra.DefinePrim("/Robot", "Xform"))
        extra.GetRootLayer().Save()
        base = Sdf.Layer.FindOrOpen(str(root / "payloads" / "base.usda"))
        base.subLayerPaths.append("geometry/base.usda")
        base.Save()
        self.context.get_stage().Reload()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(
                    plan
                    for plan in coordinator._plans
                    if plan.property_name == "physics:mass" and plan.status == "ready"
                )
                from isaacsim.asset.transformer.authoring.destination_discovery import discover_destination_sites

                with patch(
                    "isaacsim.asset.transformer.ui.save_review.discover_destination_sites",
                    wraps=discover_destination_sites,
                ) as inventory:
                    coordinator._show_picker(mass)
                    self.assertEqual(inventory.call_count, 1)
                    sites = coordinator._picker_sites
                    identifiers = tuple(site.layer_identifier for site in sites)
                    expected = (
                        root / "robot.usda",
                        root / "payloads" / "base.usda",
                        geometry / "base.usda",
                        root / "payloads" / "Physics" / "physics.usda",
                        root / "payloads" / "Physics" / "physx.usda",
                        root / "payloads" / "Physics" / "mujoco.usda",
                    )
                    self.assertTrue(
                        all(Sdf.Layer.FindOrOpen(str(path)).identifier in identifiers for path in expected), identifiers
                    )
                    self.assertEqual(len(identifiers), len(set(identifiers)))
                    await omni.kit.app.get_app().next_update_async()
                    await omni.kit.app.get_app().next_update_async()
                    widgets = {}
                    pending = [coordinator._picker.frame]
                    while pending:
                        widget = pending.pop()
                        if widget is None:
                            continue
                        if widget.identifier:
                            widgets[widget.identifier] = widget
                        pending.extend(ui.Inspector.get_children(widget))
                    for path in expected:
                        identifier = Sdf.Layer.FindOrOpen(str(path)).identifier
                        digest = hashlib.sha256(identifier.encode()).hexdigest()[:12]
                        site = next(site for site in sites if site.layer_identifier == identifier)
                        self.assertIn("save_candidate_" + digest, widgets)
                        self.assertIn(
                            coordinator._display_layer_path(identifier), widgets["save_candidate_" + digest].text
                        )
                        self.assertEqual(
                            widgets["save_candidate_row_" + digest].enabled,
                            site.editable and site.state in {"active", "empty"},
                        )
                    self.assertNotEqual(
                        widgets[
                            "save_candidate_"
                            + hashlib.sha256(Sdf.Layer.FindOrOpen(str(expected[1])).identifier.encode()).hexdigest()[
                                :12
                            ]
                        ].text,
                        widgets[
                            "save_candidate_"
                            + hashlib.sha256(Sdf.Layer.FindOrOpen(str(expected[2])).identifier.encode()).hexdigest()[
                                :12
                            ]
                        ].text,
                    )
                    coordinator._close_picker()
                    for _ in range(3):
                        await omni.kit.app.get_app().next_update_async()
                    # Stage notices may invalidate the first inventory while Kit settles.
                    # A second open at the same revision must reuse the warmed cache.
                    coordinator._show_picker(mass)
                    warmed_calls = inventory.call_count
                    revision = coordinator._stage_revision
                    coordinator._close_picker()
                    coordinator._show_picker(mass)
                    self.assertEqual(coordinator._stage_revision, revision)
                    self.assertEqual(inventory.call_count, warmed_calls)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_picker_row_selection_and_shared_footer_actions(self) -> None:
        """Rows only select; one footer pair applies the highlighted destination."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                base = Sdf.Layer.FindOrOpen(str(root / "payloads" / "base.usda")).identifier
                coordinator._show_picker(mass)
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()

                def widgets() -> dict[str, ui.Widget]:
                    """Collect currently rendered picker widgets.

                    Returns:
                        Identifier-to-widget mapping.
                    """
                    result = {}
                    pending = [coordinator._picker.frame]
                    while pending:
                        widget = pending.pop()
                        if widget is None:
                            continue
                        if widget.identifier:
                            result[widget.identifier] = widget
                        pending.extend(ui.Inspector.get_children(widget))
                    return result

                built = widgets()
                self.assertEqual(coordinator._picker_selected_identifier, mass.target_layer_identifier)
                self.assertTrue(coordinator._picker_highlights[mass.target_layer_identifier].visible)
                base_row = built["save_candidate_row_" + hashlib.sha256(base.encode()).hexdigest()[:12]]
                self.assertTrue(base_row.enabled)
                with patch.object(coordinator, "_preview_destination", side_effect=AssertionError("preview on select")):
                    base_row.call_mouse_pressed_fn(0, 0, 0, 0)
                self.assertEqual(coordinator._picker_selected_identifier, base)
                self.assertFalse(coordinator._picker_highlights[mass.target_layer_identifier].visible)
                self.assertTrue(coordinator._picker_highlights[base].visible)
                self.assertTrue(built["save_picker_apply_one"].enabled)
                self.assertTrue(built["save_picker_apply_bulk"].enabled)
                built["save_picker_apply_one"].call_clicked_fn()
                self.assertEqual(coordinator._overrides[mass.delta.id], base)
                self.assertIsNone(coordinator._picker)
                coordinator._show_picker(mass)
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                built = widgets()
                self.assertEqual(coordinator._picker_selected_identifier, base)
                with patch.object(coordinator, "_choose_destination_bulk") as bulk:
                    built["save_picker_apply_bulk"].call_clicked_fn()
                    bulk.assert_called_once_with(base)
                coordinator._close_picker()
                coordinator._destination_sites_cache.clear()
                unrelated = (
                    SimpleNamespace(
                        layer_identifier=str(Path(self._temporary.name) / "other.usda"),
                        editable=True,
                        state="active",
                        role="base",
                        reason="",
                        spec_prim_path="/Robot",
                    ),
                )
                with patch(
                    "isaacsim.asset.transformer.ui.save_review.discover_destination_sites", return_value=unrelated
                ):
                    coordinator._show_picker(mass)
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                built = widgets()
                self.assertIsNone(coordinator._picker_selected_identifier)
                self.assertFalse(built["save_picker_apply_one"].enabled)
                other_identifier = unrelated[0].layer_identifier
                other = built["save_candidate_row_" + hashlib.sha256(other_identifier.encode()).hexdigest()[:12]]
                other.call_mouse_pressed_fn(0, 0, 0, 0)
                self.assertEqual(coordinator._picker_selected_identifier, other_identifier)
                self.assertTrue(built["save_picker_apply_one"].enabled)
                coordinator._close_picker()
                coordinator._destination_sites_cache.clear()
                unavailable = (
                    SimpleNamespace(
                        layer_identifier=str(Path(self._temporary.name) / "inactive.usda"),
                        editable=False,
                        state="inactive",
                        role="base",
                        reason="Inactive variant",
                        spec_prim_path="",
                    ),
                )
                with patch(
                    "isaacsim.asset.transformer.ui.save_review.discover_destination_sites", return_value=unavailable
                ):
                    coordinator._show_picker(mass)
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                built = widgets()
                self.assertIsNone(coordinator._picker_selected_identifier)
                self.assertFalse(built["save_picker_apply_one"].enabled)
                self.assertFalse(built["save_picker_apply_bulk"].enabled)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_picker_compact_list_layout(self) -> None:
        """Six alternatives fit a usable list with compact header and footer."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(
                    plan
                    for plan in coordinator._plans
                    if plan.property_name == "physics:mass" and plan.status == "ready"
                )
                sites = tuple(
                    SimpleNamespace(
                        layer_identifier=str(root / f"payloads/choice_{index}.usda"),
                        editable=True,
                        state="active",
                        role="base",
                        reason="",
                        spec_prim_path="/Robot",
                    )
                    for index in range(6)
                )
                with patch("isaacsim.asset.transformer.ui.save_review.discover_destination_sites", return_value=sites):
                    coordinator._show_picker(mass)
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                widgets = {}
                pending = [coordinator._picker.frame]
                while pending:
                    widget = pending.pop()
                    if widget is None:
                        continue
                    if widget.identifier:
                        widgets[widget.identifier] = widget
                    pending.extend(ui.Inspector.get_children(widget))
                table = widgets["save_candidate_list"]
                self.assertGreaterEqual(table.computed_height, 220)
                self.assertEqual(widgets["save_picker_title"].computed_height, 26)
                self.assertEqual(widgets["save_picker_recommendation"].computed_height, 22)
                self.assertEqual(widgets["save_picker_footer"].computed_height, 20)
                self.assertEqual(widgets["save_picker_cancel"].computed_height, 28)
                self.assertLessEqual(
                    widgets["save_picker_cancel"].screen_position_y + widgets["save_picker_cancel"].computed_height,
                    coordinator._picker.frame.screen_position_y + coordinator._picker.frame.computed_height,
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_unmatched_field_suggests_base_and_mapped_overrides(self) -> None:
        """Unmatched fields suggest base while a mapped mass can target base or root."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                prim = stage.GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.CreateAttribute("custom:note", Sdf.ValueTypeNames.String).Set("edited")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                base = Sdf.Layer.FindOrOpen(str(root / "payloads" / "base.usda")).identifier
                note = next(plan for plan in coordinator._plans if plan.property_name == "custom:note")
                self.assertEqual(note.status, "ready", note.reason)
                self.assertEqual(note.target_layer_identifier, base)
                mass = next(
                    plan
                    for plan in coordinator._plans
                    if plan.property_name == "physics:mass" and plan.status == "ready"
                )
                for destination in (base, Sdf.Layer.FindOrOpen(str(root / "robot.usda")).identifier):
                    coordinator._show_picker(mass)
                    await omni.kit.app.get_app().next_update_async()
                    identifier = "save_candidate_row_" + hashlib.sha256(destination.encode()).hexdigest()[:12]
                    pending = [coordinator._picker.frame]
                    choice = None
                    while pending:
                        widget = pending.pop()
                        if widget.identifier == identifier:
                            choice = widget
                            break
                        pending.extend(ui.Inspector.get_children(widget))
                    self.assertIsNotNone(choice)
                    self.assertTrue(choice.enabled)
                    choice.call_mouse_pressed_fn(0, 0, 0, 0)
                    self.assertEqual(coordinator._picker_selected_identifier, destination)
                    pending = [coordinator._picker.frame]
                    apply_one = None
                    while pending:
                        widget = pending.pop()
                        if widget is None:
                            continue
                        if widget.identifier == "save_picker_apply_one":
                            apply_one = widget
                            break
                        pending.extend(ui.Inspector.get_children(widget))
                    self.assertIsNotNone(apply_one)
                    apply_one.call_clicked_fn()
                    self.assertEqual(coordinator._overrides.get(mass.delta.id), destination)
                self.assertEqual(prim.GetAttribute("physics:mass").Get(), 5.0)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_unchanged_transform_ops_do_not_clutter_translation_review(self) -> None:
        """Only a real translation change appears beside redundant scale and op order."""
        root = self._open_structured_asset()
        base = Usd.Stage.Open(str(root / "payloads" / "base.usda"))
        UsdGeom.Xformable(base.GetPrimAtPath("/Robot")).AddScaleOp().Set(Gf.Vec3d(1.0, 1.0, 1.0))
        base.GetRootLayer().Save()
        stage = self.context.get_stage()
        stage.Reload()
        prim = stage.GetPrimAtPath("/Robot")
        scale = prim.GetAttribute("xformOp:scale").Get()
        order = prim.GetAttribute("xformOpOrder").Get()
        self.assertIsNotNone(scale)
        self.assertIsNotNone(order)
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim.GetAttribute("xformOp:scale").Set(scale)
                prim.GetAttribute("xformOpOrder").Set(order)
                prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(2.0, 0.0, 0.0))
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                names = {plan.property_name for plan in coordinator._plans}
                self.assertIn("xformOp:translate", names)
                self.assertNotIn("xformOp:scale", names)
                self.assertNotIn("xformOpOrder", names)
                self.assertEqual(
                    tuple(plan.property_name for plan in coordinator._plans if plan.status == "ready"),
                    ("xformOp:translate",),
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_metadata_only_over_is_not_a_save_unit(self) -> None:
        """A display label alone creates no attribute data row or file write."""
        root = self._open_structured_asset()
        physics_path = root / "payloads" / "Physics" / "physics.usda"
        before = physics_path.read_bytes()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").SetDisplayName(
                    "Friendly mass"
                )
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertFalse(any(plan.property_name == "physics:mass" for plan in coordinator._plans))
                self.assertIn("metadata-only edits are not listed", coordinator._status)
                self.assertEqual(physics_path.read_bytes(), before)
                self.assertIsNotNone(coordinator._dialog)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_metadata_only_attribute_change_does_not_move_spec(self) -> None:
        """A standalone documentation edit leaves its source and destination files untouched."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        attribute = stage.GetPrimAtPath("/Robot").CreateAttribute("custom:labelled", Sdf.ValueTypeNames.Float)
        attribute.Set(3.0)
        self.assertTrue(stage.GetRootLayer().Save())
        source_path = root / "robot.usda"
        destination_path = root / "payloads" / "Physics" / "physics.usda"
        before_source = source_path.read_bytes()
        before_destination = destination_path.read_bytes()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                attribute.SetDisplayName("Labelled mass")
                attribute.SetDocumentation("Reviewer note")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertFalse(any(plan.property_name == "custom:labelled" for plan in coordinator._plans))
                self.assertIn("metadata-only edits are not listed", coordinator._status)
                self.assertEqual(source_path.read_bytes(), before_source)
                self.assertEqual(destination_path.read_bytes(), before_destination)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_attribute_metadata_and_samples_share_one_review_row(self) -> None:
        """Attribute fields share a destination; prim metadata stays independent."""
        self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim = self.context.get_stage().GetPrimAtPath("/Robot")
                prim.SetCustomDataByKey("reviewNote", "ready")
                mass = prim.GetAttribute("physics:mass")
                mass.SetDocumentation("mass reviewed")
                mass.SetDisplayName("Mass for review")
                mass.Set(8.0, Usd.TimeCode(1))
                sampled = prim.CreateAttribute("custom:sampled", Sdf.ValueTypeNames.Float)
                sampled.Set(7.0, Usd.TimeCode(1))
                sampled.SetDisplayName("Sampled for review")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertFalse(
                    any(
                        plan.delta.field in {"displayName", "documentation", "timeSamples"}
                        for plan in coordinator._plans
                    )
                )
                mass_plans = [plan for plan in coordinator._plans if plan.property_name == "physics:mass"]
                sampled_plans = [plan for plan in coordinator._plans if plan.property_name == "custom:sampled"]
                self.assertEqual(len(mass_plans), 1)
                self.assertEqual(len(sampled_plans), 1)
                self.assertEqual(mass_plans[0].delta.field, "attributeSpec")
                self.assertEqual(sampled_plans[0].delta.field, "attributeSpec")
                self.assertEqual(sampled_plans[0].status, "ready")
                metadata = next(
                    plan
                    for plan in coordinator._plans
                    if plan.status == "ready" and plan.delta.field == "customData" and not plan.property_name
                )
                self.assertTrue(coordinator._selection[sampled_plans[0].delta.id].get_value_as_bool())
                for _attempt in range(8):
                    if coordinator._tree_model is not None:
                        break
                    await omni.kit.app.get_app().next_update_async()
                self.assertIsNotNone(coordinator._tree_model)
                self.assertEqual(coordinator._tree_model.leaves[sampled_plans[0].delta.id].label, "Sampled for review")
                coordinator._show_picker(metadata)
                await omni.kit.app.get_app().next_update_async()
                titles = []
                pending = [coordinator._picker.frame]
                while pending:
                    widget = pending.pop()
                    if widget.identifier == "save_picker_title":
                        titles.append(widget.text)
                    pending.extend(ui.Inspector.get_children(widget))
                self.assertEqual(titles, ["Destination for /Robot [customData]"])
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_unchanged_destination_data_is_omitted_without_clearing_source(self) -> None:
        """A redundant override leaves its authored source opinion and is reversible."""
        root = self._open_structured_asset()
        base_path = root / "payloads" / "base.usda"
        base = Usd.Stage.Open(str(base_path))
        base.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
        base.GetRootLayer().Save()
        stage = self.context.get_stage()
        stage.Reload()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                self.assertEqual(mass.status, "ready")
                self.assertTrue(coordinator._selection[mass.delta.id].get_value_as_bool())
                coordinator._choose_destination(mass, Sdf.Layer.FindOrOpen(str(base_path)).identifier)
                self.assertNotIn(mass, coordinator._plans)
                self.assertNotIn(mass.delta.id, coordinator._selection)
                self.assertIn(mass.delta.id, coordinator._omitted_noops)
                self.assertEqual(stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").GetInfo("default"), 5.0)
                saved_physics = Usd.Stage.Open(
                    Sdf.Layer.OpenAsAnonymous(str(root / "payloads" / "Physics" / "physics.usda"))
                )
                self.assertEqual(saved_physics.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Get(), 1.0)
                coordinator._replan_profile()
                await coordinator._planning_task
                self.assertTrue(any(plan.property_name == "physics:mass" for plan in coordinator._plans))
                self.assertFalse(coordinator._omitted_noops)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_unsaved_destination_match_remains_in_review(self) -> None:
        """A matching live destination cannot hide a different persisted value."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                destination = Sdf.Layer.FindOrOpen(str(root / "payloads" / "Physics" / "physics.usda"))
                destination.GetAttributeAtPath("/Robot.physics:mass").default = 5.0
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                source = stage.GetRootLayer().identifier
                self.assertTrue(
                    any(
                        plan.property_name == "physics:mass"
                        and plan.delta.layer_identifier == source
                        and plan.status == "ready"
                        for plan in coordinator._plans
                    )
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_default_noop_is_hidden_but_time_samples_stay_visible(self) -> None:
        """A copied default vanishes, while authored sample data still needs Save."""
        self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                mass = self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass")
                mass.Set(1.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertFalse(any(plan.property_name == "physics:mass" for plan in coordinator._plans))
                self.assertEqual(len(coordinator._omitted_noops), 1)
                self.assertIn("No destination data changes need saving", coordinator._status)
                self.assertEqual(
                    self.context.get_stage()
                    .GetRootLayer()
                    .GetAttributeAtPath("/Robot.physics:mass")
                    .GetInfo("default"),
                    1.0,
                )
                coordinator._cancel()
                mass.Set(2.0, Usd.TimeCode(1))
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertTrue(
                    any(plan.property_name == "physics:mass" and plan.status == "ready" for plan in coordinator._plans)
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_bulk_noop_override_omits_only_redundant_destination(self) -> None:
        """Bulk review keeps changed data and leaves redundant source opinions authored."""
        root = self._open_structured_asset()
        base_path = root / "payloads" / "base.usda"
        base = Usd.Stage.Open(str(base_path))
        base_prim = base.GetPrimAtPath("/Robot")
        base_prim.GetAttribute("physics:mass").Set(5.0)
        base_prim.CreateAttribute("physics:density", Sdf.ValueTypeNames.Float).Set(1.0)
        base.GetRootLayer().Save()
        stage = self.context.get_stage()
        stage.Reload()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim = stage.GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.GetAttribute("physics:density").Set(2.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                density = next(plan for plan in coordinator._plans if plan.property_name == "physics:density")
                self.assertEqual(mass.target_layer_identifier, density.target_layer_identifier)
                coordinator._show_picker(mass)
                await omni.kit.app.get_app().next_update_async()
                coordinator._yield_frame = omni.kit.app.get_app().next_update_async
                base_identifier = Sdf.Layer.FindOrOpen(str(base_path)).identifier
                coordinator._choose_destination_bulk(base_identifier)
                task = coordinator._bulk_task
                self.assertIsNotNone(task)
                await task
                self.assertNotIn(mass, coordinator._plans)
                self.assertIn(density, coordinator._plans)
                self.assertNotIn(mass.delta.id, coordinator._selection)
                self.assertEqual(coordinator._overrides[density.delta.id], base_identifier)
                self.assertEqual(stage.GetRootLayer().GetAttributeAtPath("/Robot.physics:mass").GetInfo("default"), 5.0)
                self.assertIn("omitted 1", coordinator._status)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_profile_picker_temporarily_releases_modal_review(self) -> None:
        """Native browse, Cancel, and Select remain clickable above Review Save."""
        root = self._open_structured_asset()
        profile_path = root / "custom_profile.json"
        profile_path.write_text(self._default_profile().to_json())
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                dialog = coordinator._dialog
                self.assertIsNotNone(dialog)

                def widget(identifier: str, frame: ui.Frame) -> ui.Widget | None:
                    """Find one real Kit widget in a modal frame.

                    Args:
                        identifier: Stable widget identifier.
                        frame: Native window frame to traverse.

                    Returns:
                        Matching widget, if rendered.
                    """
                    pending = [frame]
                    while pending:
                        candidate = pending.pop()
                        if candidate is None:
                            continue
                        if candidate.identifier == identifier:
                            return candidate
                        pending.extend(ui.Inspector.get_children(candidate))
                    return None

                browse = widget("save_browse_profile", dialog.frame)
                self.assertIsNotNone(browse)
                browse.call_clicked_fn()
                self.assertFalse(dialog.visible)
                picker = coordinator._profile_picker
                self.assertIsNotNone(picker)
                for _attempt in range(8):
                    await omni.kit.app.get_app().next_update_async()
                    if picker._window.visible:
                        break
                self.assertTrue(picker._window.visible)
                cancel = widget("filepicker_cancel_button", picker._window.frame)
                self.assertIsNotNone(cancel)
                cancel.call_clicked_fn()
                self.assertIsNone(coordinator._profile_picker)
                self.assertTrue(dialog.visible)
                self.assertNotEqual(coordinator._profile_path.get_value_as_string(), str(profile_path))
                coordinator._browse_profile()
                picker = coordinator._profile_picker
                for _attempt in range(8):
                    await omni.kit.app.get_app().next_update_async()
                    if picker._window.visible:
                        break
                self.assertTrue(picker._window.visible)
                self.assertFalse(dialog.visible)
                picker._window.visible = False
                self.assertIsNone(coordinator._profile_picker)
                self.assertTrue(dialog.visible)
                coordinator._browse_profile()
                picker = coordinator._profile_picker
                for _attempt in range(8):
                    await omni.kit.app.get_app().next_update_async()
                    if picker._window.visible:
                        break
                self.assertTrue(picker._window.visible)
                self.assertFalse(dialog.visible)
                picker.set_current_directory(str(root) + os.sep)
                picker.set_filename(profile_path.name)
                await omni.kit.app.get_app().next_update_async()
                apply = widget("filepicker_apply_button", picker._window.frame)
                self.assertIsNotNone(apply)
                apply.call_clicked_fn()
                self.assertIsNone(coordinator._profile_picker)
                self.assertEqual(coordinator._profile_path.get_value_as_string(), str(profile_path))
                self.assertTrue(coordinator._dialog.visible)
                if coordinator._planning_task is not None:
                    await coordinator._planning_task
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_save_tree_viewport_and_name_column_grow_with_modal(self) -> None:
        """Review Save gives added width and height to its scrollable attribute tree."""
        self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(5.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                dialog = coordinator._dialog

                def dimensions() -> tuple[float, float, float, bool]:
                    """Read native viewport, first-column, and Browse layout bounds.

                    Returns:
                        Width, height, first-column width, and Browse containment.
                    """
                    found = {}
                    pending = [dialog.frame]
                    while pending:
                        widget = pending.pop()
                        if widget is None:
                            continue
                        if widget.identifier:
                            found[widget.identifier] = widget
                        pending.extend(ui.Inspector.get_children(widget))
                    table = found["save_table"]
                    row = next(widget for key, widget in found.items() if key.startswith("save_branch_row_"))
                    browse = found["save_browse_profile"]
                    contained = (
                        browse.screen_position_x + browse.computed_width
                        <= dialog.frame.screen_position_x + dialog.frame.computed_width
                    )
                    return table.computed_width, table.computed_height, row.computed_width, contained

                for _attempt in range(8):
                    await omni.kit.app.get_app().next_update_async()
                    if coordinator._tree_model is not None and coordinator._tree_model.leaves:
                        break
                before = dimensions()
                self.assertTrue(before[3])
                dialog.width = 1350
                dialog.height = 900
                for _attempt in range(8):
                    await omni.kit.app.get_app().next_update_async()
                after = dimensions()
                self.assertGreater(after[0], before[0] + 200)
                self.assertGreater(after[1], before[1] + 100)
                self.assertGreater(after[2], before[2] + 200)
                self.assertTrue(after[3])
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_bulk_destination_updates_all_compatible_fields(self) -> None:
        """Bulk target changes every selected field with a unique active mapping."""
        root = self._open_structured_asset()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim = self.context.get_stage().GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.CreateAttribute("physics:density", Sdf.ValueTypeNames.Float).Set(9.0)
                prim.CreateAttribute("robotNote", Sdf.ValueTypeNames.String).Set("pending")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(
                    plan
                    for plan in coordinator._plans
                    if plan.property_name == "physics:mass" and plan.status == "ready"
                )
                density = next(
                    plan
                    for plan in coordinator._plans
                    if plan.property_name == "physics:density" and plan.status == "ready"
                )
                structure = (
                    __import__("isaacsim.asset.transformer.authoring.structure", fromlist=["AssetStructureDetector"])
                    .AssetStructureDetector()
                    .inspect(self.context.get_stage(), "/Robot")
                )
                target = next(
                    identifier for identifier in structure.engine_layer_identifiers if identifier.endswith("physx.usda")
                )
                note = next(
                    plan
                    for plan in coordinator._plans
                    if plan.property_name == "robotNote" and plan.delta.field == "attributeSpec"
                )
                self.assertNotEqual(note.target_layer_identifier, mass.target_layer_identifier)
                coordinator._choose_destination(mass, str(root / "payloads" / "base.usda"))
                coordinator._choose_destination(note, mass.target_layer_identifier)
                self.assertEqual(coordinator._overrides[note.delta.id], mass.target_layer_identifier)
                coordinator._show_picker(mass)
                await omni.kit.app.get_app().next_update_async()
                coordinator._yield_frame = omni.kit.app.get_app().next_update_async
                coordinator._choose_destination_bulk(target)
                bulk_task = coordinator._bulk_task
                self.assertIsNotNone(bulk_task)
                await bulk_task
                self.assertEqual(coordinator._overrides[mass.delta.id], target)
                self.assertEqual(coordinator._overrides[density.delta.id], target)
                self.assertEqual(coordinator._overrides[note.delta.id], mass.target_layer_identifier)
                self.assertEqual((root / "robot.usda").exists(), True)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_bulk_destination_click_returns_before_preview_and_cancel_writes_nothing(self) -> None:
        """The button yields a frame and Cancel prevents any destination update."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                prim = stage.GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.CreateAttribute("physics:density", Sdf.ValueTypeNames.Float).Set(2.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                coordinator._show_picker(mass)
                await omni.kit.app.get_app().next_update_async()
                target = str(root / "payloads" / "Physics" / "physx.usda")
                before = dict(coordinator._overrides)
                root_bytes = (root / "robot.usda").read_bytes()
                gate = asyncio.Event()
                coordinator._yield_frame = gate.wait
                with patch.object(
                    SavePreviewContext, "preview", side_effect=AssertionError("preview ran in click")
                ) as call:
                    coordinator._choose_destination_bulk(target)
                    task = coordinator._bulk_task
                    self.assertIsNotNone(task)
                    self.assertFalse(task.done())
                    call.assert_not_called()
                    self.assertEqual(coordinator._overrides, before)
                    self.assertIn("Checking", coordinator._picker_status)
                    coordinator._choose_destination_bulk(target)
                    self.assertIs(coordinator._bulk_task, task)
                    coordinator._close_picker()
                    gate.set()
                    await asyncio.gather(task, return_exceptions=True)
                    call.assert_not_called()
                self.assertEqual(coordinator._overrides, before)
                self.assertEqual((root / "robot.usda").read_bytes(), root_bytes)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_bulk_destination_stage_edit_discards_partial_previews(self) -> None:
        """A USD notice during chunked preview leaves all overrides untouched."""
        root = self._open_structured_asset()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review._built_in_profile", return_value=self._default_profile()),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                prim = stage.GetPrimAtPath("/Robot")
                prim.GetAttribute("physics:mass").Set(5.0)
                prim.CreateAttribute("physics:density", Sdf.ValueTypeNames.Float).Set(2.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                mass = next(plan for plan in coordinator._plans if plan.property_name == "physics:mass")
                coordinator._show_picker(mass)
                await omni.kit.app.get_app().next_update_async()
                coordinator._yield_frame = omni.kit.app.get_app().next_update_async
                target = str(root / "payloads" / "Physics" / "physx.usda")
                before = dict(coordinator._overrides)
                root_bytes = (root / "robot.usda").read_bytes()
                original_preview = SavePreviewContext.preview
                calls = 0

                def interrupt_after_first(context: SavePreviewContext, plan: object, **kwargs: object) -> object:
                    """Deliver an external USD edit after one real cached preview.

                    Args:
                        context: Operation-scoped preview context.
                        plan: Currently previewed Save plan.
                        **kwargs: Preview selection and override arguments.

                    Returns:
                        Real core preview before the injected stage edit.
                    """
                    nonlocal calls
                    result = original_preview(context, plan, **kwargs)
                    calls += 1
                    if calls == 1:
                        prim.GetAttribute("physics:mass").Set(6.0)
                    return result

                with patch.object(SavePreviewContext, "preview", new=interrupt_after_first):
                    coordinator._choose_destination_bulk(target)
                    task = coordinator._bulk_task
                    self.assertIsNotNone(task)
                    await task
                    await omni.kit.app.get_app().next_update_async()
                self.assertGreaterEqual(calls, 1)
                self.assertEqual(coordinator._overrides, before)
                self.assertEqual((root / "robot.usda").read_bytes(), root_bytes)
                self.assertIsNotNone(coordinator._picker)
                self.assertIn(
                    "Stage changed",
                    coordinator._picker_status,
                    f"status={coordinator._status!r}, revision={coordinator._stage_revision}, "
                    f"generation={coordinator._bulk_generation}, task_cancelled={task.cancelled()}, "
                    f"task_exception={task.exception() if not task.cancelled() else None!r}",
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_scene_only_edit_does_not_claim_asset_save(self) -> None:
        """A referenced eligible robot does not capture unrelated scene edits."""
        root = self._open_structured_asset()
        scene = Usd.Stage.CreateNew(str(root / "scene.usda"))
        scene.DefinePrim("/World", "Xform")
        robot = scene.DefinePrim("/World/Robot", "Xform")
        robot.GetReferences().AddReference("robot.usda", "/Robot")
        scene.GetRootLayer().Save()
        self.context.open_stage(str(root / "scene.usda"))
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                world = self.context.get_stage().GetPrimAtPath("/World")
                world.CreateAttribute("sceneNote", Sdf.ValueTypeNames.String).Set("draft")
                with patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native:
                    self.assertTrue(coordinator._on_save())
                    await coordinator._planning_task
                    native.assert_called_once_with("omni.kit.window.file", "save")
                self.assertIsNone(coordinator._dialog)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_stage_replacement_closes_review(self) -> None:
        """An open review cannot retain a prior stage after replacement."""
        root = self._open_structured_asset()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(3.0)
                before = (root / "robot.usda").read_bytes()
                with patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native:
                    self.assertTrue(coordinator._on_save())
                    task = coordinator._planning_task
                    await asyncio.sleep(0)
                    self.context.new_stage()
                    coordinator._attach_stage()
                    await asyncio.sleep(0)
                    self.assertTrue(task.done())
                    native.assert_not_called()
                self.assertIsNone(coordinator._dialog)
                self.assertIs(coordinator._stage, self.context.get_stage())
                self.assertEqual((root / "robot.usda").read_bytes(), before)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_cancel_during_preparation_writes_nothing(self) -> None:
        """Esc-style cancellation invalidates the generation before routing."""
        root = self._open_structured_asset()
        before = (root / "robot.usda").read_bytes()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.context.get_stage().GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(7.0)
                self.assertTrue(coordinator._on_save())
                dialog = coordinator._dialog
                task = coordinator._planning_task
                self.assertTrue(coordinator._on_save())
                self.assertIs(coordinator._dialog, dialog)
                self.assertIs(coordinator._planning_task, task)
                await asyncio.sleep(0)
                coordinator._cancel()
                await asyncio.sleep(0)
                self.assertTrue(task.done())
                self.assertIsNone(coordinator._dialog)
                self.assertEqual((root / "robot.usda").read_bytes(), before)
                native.assert_not_called()
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_stage_edit_during_planning_cancels_fallback(self) -> None:
        """A same-stage USD edit invalidates an in-flight eligibility decision."""
        stage = self.context.get_stage()
        for index in range(20):
            stage.DefinePrim(f"/Generic_{index:02}", "Xform")
        pause = asyncio.Event()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = pause.wait
            try:
                self.assertTrue(coordinator._on_save())
                task = coordinator._planning_task
                await asyncio.sleep(0)
                self.assertFalse(task.done())
                stage.DefinePrim("/Generic_External", "Xform")
                pause.set()
                await asyncio.sleep(0)
                self.assertTrue(task.done())
                self.assertIsNone(coordinator._dialog)
                native.assert_not_called()
            finally:
                coordinator.destroy()

    async def test_large_legacy_stage_delegates_once_after_progress(self) -> None:
        """Candidate scan renders progress without inspecting geometry-like descendants."""
        stage = self.context.get_stage()
        for index in range(256):
            stage.DefinePrim(f"/Generic_{index:03}", "Xform")
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
            patch("isaacsim.asset.transformer.ui.save_review.AssetStructureDetector.inspect") as inspect,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                with patch.object(coordinator, "_progress", wraps=coordinator._progress) as progress:
                    self.assertTrue(coordinator._on_save())
                    self.assertTrue(coordinator._preparing)
                    self.assertIsNotNone(coordinator._dialog)
                    inspect.assert_not_called()
                    await coordinator._planning_task
                self.assertTrue(any("scanned" in call.args[0] for call in progress.call_args_list))
                inspect.assert_not_called()
                self.assertIsNone(coordinator._dialog)
                native.assert_called_once_with("omni.kit.window.file", "save")
            finally:
                coordinator.destroy()

    async def test_cancel_after_scanning_progress_writes_nothing(self) -> None:
        """A visible mid-scan Cancel stops legacy fallback before a native write."""
        stage = self.context.get_stage()
        for index in range(256):
            stage.DefinePrim(f"/Generic_{index:03}", "Xform")
        reached_scan = asyncio.Event()
        resume = asyncio.Event()
        yields = 0

        async def pause_after_progress() -> None:
            nonlocal yields
            yields += 1
            if yields > 1:
                reached_scan.set()
                await resume.wait()
            else:
                await asyncio.sleep(0)

        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = pause_after_progress
            try:
                self.assertTrue(coordinator._on_save())
                task = coordinator._planning_task
                await asyncio.wait_for(reached_scan.wait(), timeout=5)
                self.assertIn("scanned", coordinator._status)
                self.assertIsNotNone(coordinator._dialog)
                self.assertTrue(coordinator._dialog.visible)
                coordinator._cancel()
                resume.set()
                await asyncio.sleep(0)
                self.assertTrue(task.done())
                self.assertIsNone(coordinator._dialog)
                native.assert_not_called()
            finally:
                coordinator.destroy()

    async def test_unresolved_physics_asset_save_stays_open_without_native_write(self) -> None:
        """A broken physics sublayer requires explicit review instead of a native Save."""
        root = self._open_structured_asset()
        engine = Sdf.Layer.Find(str(root / "payloads" / "Physics" / "physx.usda"))
        engine.subLayerPaths = ["missing_shared.usda"]
        self.assertTrue(engine.Save())
        stage = self.context.get_stage()
        from isaacsim.asset.transformer.authoring.structure import AssetStructureDetector, Eligibility

        structure = AssetStructureDetector().inspect(stage, "/Robot")
        self.assertEqual(structure.status, Eligibility.INDETERMINATE)
        self.assertIn("shared sublayer", structure.reason)
        before = (root / "robot.usda").read_bytes()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim = stage.GetPrimAtPath("/Robot")
                with prim.GetVariantSet("Physics").GetVariantEditContext():
                    prim.CreateAttribute("robotNote", Sdf.ValueTypeNames.String).Set("draft")
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertIsNotNone(coordinator._dialog)
                self.assertTrue(coordinator._dialog.visible)
                self.assertIn("shared sublayer", coordinator._status)
                self.assertIn("No files were saved", coordinator._status)
                self.assertFalse(any(plan.status == "ready" for plan in coordinator._plans))
                native.assert_not_called()
                self.assertEqual((root / "robot.usda").read_bytes(), before)
                coordinator._cancel()
                native.assert_not_called()
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_unrouted_structured_asset_save_stays_open_without_native_write(self) -> None:
        """Editor-authored fields in an asset layer never fall through to native Save."""
        self._open_structured_asset()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        from isaacsim.asset.transformer.authoring.structure import AssetStructureDetector, Eligibility

        structure = AssetStructureDetector().inspect(self.context.get_stage(), "/Robot")
        self.assertEqual(structure.status, Eligibility.ELIGIBLE, structure.reason)
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertIsNotNone(
                    coordinator._dialog,
                    coordinator._status
                    + " dirty="
                    + repr(
                        [
                            (Path(layer.identifier).name, layer.dirty)
                            for layer in self.context.get_stage().GetUsedLayers()
                        ]
                    ),
                )
                self.assertTrue(coordinator._dialog.visible)
                self.assertIn("No attribute data changes to route", coordinator._status)
                native.assert_not_called()
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_dirty_unmappable_asset_never_falls_through_to_native_save(self) -> None:
        """A dirty structured stage with no recognized deltas remains an explicit review."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        before = (root / "robot.usda").read_bytes()
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review.collect_authored_deltas_iter", return_value=iter(((),))),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage.GetRootLayer().comment = "unmappable pending change"
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                self.assertIsNotNone(coordinator._dialog)
                self.assertIn("No attribute data changes to route", coordinator._status)
                native.assert_not_called()
                self.assertEqual((root / "robot.usda").read_bytes(), before)
                dialog = coordinator._dialog
                await self._click_review_save(coordinator)
                self.assertIsNone(coordinator._dialog, coordinator._status)
                self.assertFalse(dialog.visible)
                self.assertEqual(
                    Sdf.Layer.OpenAsAnonymous(str(root / "robot.usda")).comment, "unmappable pending change"
                )
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    async def test_native_main_save_then_targeted_save(self) -> None:
        """A native root checkpoint does not stale the next targeted transaction."""
        root = self._open_structured_asset()
        with (
            patch(
                "isaacsim.asset.transformer.ui.save_review.register_save_handler",
                return_value=lambda: None,
            ),
            patch(
                "isaacsim.asset.transformer.ui.save_review._built_in_profile",
                return_value=self._default_profile(),
            ),
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                stage = self.context.get_stage()
                stage.GetRootLayer().comment = "native first"
                self.assertTrue(stage.GetRootLayer().Save())
                coordinator._checkpoint_native_save()
                self.assertEqual(
                    dict(coordinator._baseline.layer_text)[stage.GetRootLayer().identifier],
                    stage.GetRootLayer().ExportToString(),
                )
                stage.GetPrimAtPath("/Robot").GetAttribute("physics:mass").Set(6.0)
                self.assertTrue(coordinator._on_save())
                await coordinator._planning_task
                coordinator._validate_selection()
                self.assertIsNone(coordinator._dialog, coordinator._status)
                saved = Sdf.Layer.OpenAsAnonymous(str(root / "payloads" / "Physics" / "physics.usda"))
                self.assertEqual(saved.GetAttributeAtPath("/Robot.physics:mass").default, 6.0)
            finally:
                coordinator.destroy()
                self._temporary.cleanup()

    def test_local_readonly_and_command_undo_permissions(self) -> None:
        """Read-only local files and changed permissions block edits and undo/redo."""
        root = self._open_structured_asset()
        stage = self.context.get_stage()
        target = stage.GetRootLayer()
        path = root / "robot.usda"
        original_mode = path.stat().st_mode & 0o777
        try:
            os.chmod(path, 0o400)
            self.assertFalse(_layer_editable(self.context, target))
            os.chmod(path, original_mode)
            prim = stage.GetPrimAtPath("/Robot")
            prim.GetAttribute("physics:mass").Set(1.0)
            plan = plan_property_edit(
                stage, "/Robot", "physics:mass", target.identifier, "2.0", target_spec_prim_path="/Robot"
            )
            command = AuthorPropertyEditCommand(stage, plan, self.context)
            command.do()
            self.assertEqual(prim.GetAttribute("physics:mass").Get(), 2.0)
            target.SetPermissionToEdit(False)
            with self.assertRaises(EditConflictError):
                command.undo()
            target.SetPermissionToEdit(True)
            command.undo()
            self.assertEqual(prim.GetAttribute("physics:mass").Get(), 1.0)
            os.chmod(path, 0o400)
            with self.assertRaises(EditConflictError):
                command.do()
            os.chmod(path, original_mode)
            command.do()
            self.assertEqual(prim.GetAttribute("physics:mass").Get(), 2.0)
        finally:
            target.SetPermissionToEdit(True)
            os.chmod(path, original_mode)
            self._temporary.cleanup()

    async def test_layer_stack_does_not_offer_feature_controls(self) -> None:
        """Even a recognized robot presents composition, not feature actions."""
        self._open_structured_asset()
        stage = self.context.get_stage()
        self.context.get_selection().set_selected_prim_paths(["/Robot"], False)
        before = {layer.identifier: layer.ExportToString() for layer in stage.GetUsedLayers()}
        inspector = LayerStackInspector()
        try:
            inspector.show(True)
            await omni.kit.app.get_app().next_update_async()
            await omni.kit.app.get_app().next_update_async()
            pending = [inspector._window.frame]
            identifiers = []
            buttons = []
            while pending:
                widget = pending.pop()
                identifiers.append(widget.identifier)
                if isinstance(widget, ui.Button):
                    buttons.append(widget.text)
                pending.extend(ui.Inspector.get_children(widget))
            self.assertTrue(inspector._inspect_prim().sites)
            self.assertFalse(any(name.startswith("layer_stack_preview_") for name in identifiers))
            self.assertNotIn("layer_stack_persist_preview", identifiers)
            self.assertNotIn("layer_stack_create_feature", identifiers)
            self.assertNotIn("Create Feature...", buttons)
            self.assertEqual({layer.identifier: layer.ExportToString() for layer in stage.GetUsedLayers()}, before)
        finally:
            inspector.destroy()

    async def test_constructed_rows_select_on_mouse_press(self) -> None:
        """Real property and composition ZStack clicks select mapped inspector rows."""
        stage = self.context.get_stage()
        prim = stage.DefinePrim("/Robot", "Xform")
        prim.CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(1.0)
        self.context.get_selection().set_selected_prim_paths(["/Robot"], False)
        inspector = LayerStackInspector()
        try:
            inspector.show(True)
            await omni.kit.app.get_app().next_update_async()
            await omni.kit.app.get_app().next_update_async()

            def row_by_identifier(identifier: str) -> ui.Widget:
                """Find a built row through Omni UI's real widget tree.

                Args:
                    identifier: Stable inspector row identifier.

                Returns:
                    Constructed row widget.
                """
                pending = [inspector._window.frame]
                while pending:
                    widget = pending.pop()
                    if widget.identifier == identifier:
                        return widget
                    pending.extend(ui.Inspector.get_children(widget))
                self.fail(f"Inspector row {identifier!r} was not constructed")

            property_id = "property_" + hashlib.sha256(b"mass").hexdigest()[:12]
            row_by_identifier(property_id).call_mouse_pressed_fn(0, 0, 0, 0)
            self.assertEqual(inspector._property_name, "mass")
            await omni.kit.app.get_app().next_update_async()

            site = inspect_prim(stage, "/Robot").sites[0]
            layer_id = "layer_" + hashlib.sha256((site.layer_identifier + site.spec_path).encode()).hexdigest()[:12]
            row_by_identifier(layer_id).call_mouse_pressed_fn(0, 0, 0, 0)
            self.assertEqual(inspector._layer_identifier, site.layer_identifier)
            self.assertEqual(inspector._spec_prim_path, site.spec_path)
        finally:
            inspector.destroy()

    def test_inspector_mapped_edit_undo_redo(self) -> None:
        """The selected layer is explicit and one Kit command reverses the core edit."""
        stage = self.context.get_stage()
        prim = stage.DefinePrim("/Robot", "Xform")
        prim.CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(1.0)
        self.context.get_selection().set_selected_prim_paths(["/Robot"], False)
        inspector = LayerStackInspector()
        try:
            inspector.show(True)
            inspector._choose_property("mass")
            site = inspect_prim(stage, "/Robot").sites[0]
            inspector._choose_layer(site.layer_identifier, site.spec_path)
            inspector._value.set_value("2.0")
            inspector._apply()
            self.assertEqual(prim.GetAttribute("mass").Get(), 2.0)
            omni.kit.undo.undo()
            self.assertEqual(prim.GetAttribute("mass").Get(), 1.0)
            omni.kit.undo.redo()
            self.assertEqual(prim.GetAttribute("mass").Get(), 2.0)
        finally:
            inspector.destroy()

    def test_legacy_stage_delegates_interactive_save(self) -> None:
        """A generic stage with edits consumes no Save hook dispatch."""
        stage = self.context.get_stage()
        stage.DefinePrim("/Generic", "Xform")
        with patch(
            "isaacsim.asset.transformer.ui.save_review.register_save_handler",
            return_value=lambda: None,
        ):
            coordinator = SaveCoordinator()
            try:
                stage.GetPrimAtPath("/Generic").CreateAttribute("height", Sdf.ValueTypeNames.Float).Set(2.0)
                self.assertFalse(coordinator._on_save())
                self.assertIsNone(coordinator._dialog)
            finally:
                coordinator.destroy()

    async def test_broken_reference_without_structured_asset_uses_native_save(self) -> None:
        """An unresolved generic reference delegates exactly one native Save after review."""
        stage = self.context.get_stage()
        prim = stage.DefinePrim("/Generic", "Xform")
        prim.GetReferences().AddReference("missing_asset.usda")
        with (
            patch("isaacsim.asset.transformer.ui.save_review.register_save_handler", return_value=lambda: None),
            patch("isaacsim.asset.transformer.ui.save_review.omni.kit.actions.core.execute_action") as native,
        ):
            coordinator = SaveCoordinator()
            coordinator._yield_frame = lambda: asyncio.sleep(0)
            try:
                prim.CreateAttribute("height", Sdf.ValueTypeNames.Float).Set(2.0)
                self.assertTrue(coordinator._on_save())
                self.assertIsNotNone(coordinator._dialog)
                await coordinator._planning_task
                native.assert_called_once_with("omni.kit.window.file", "save")
                self.assertIsNone(coordinator._dialog)
            finally:
                coordinator.destroy()

    def test_cancel_review_writes_nothing(self) -> None:
        """Dismissing a review leaves the stage's live layer and disk untouched."""
        stage = self.context.get_stage()
        stage.DefinePrim("/Robot", "Xform")
        with patch(
            "isaacsim.asset.transformer.ui.save_review.register_save_handler",
            return_value=lambda: None,
        ):
            coordinator = SaveCoordinator()
            try:
                before = stage.GetRootLayer().ExportToString()
                coordinator._plans = ()
                coordinator._open_dialog()
                coordinator._cancel()
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)
                self.assertIsNone(coordinator._dialog)
            finally:
                coordinator.destroy()
