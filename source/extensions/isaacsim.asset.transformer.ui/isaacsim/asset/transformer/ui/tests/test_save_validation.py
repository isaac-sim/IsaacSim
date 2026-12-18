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

"""Optional saved-validation controls and reviewed Save completion sequencing."""

from __future__ import annotations

import asyncio
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import carb.input
import omni.kit.app
import omni.kit.test
import omni.kit.ui_test as ui_test
import omni.ui as ui
from isaacsim.asset.transformer.ui.save_review import SaveCoordinator
from isaacsim.asset.transformer.ui.save_validation import SavedValidationRequest, SaveValidationSection
from pxr import Sdf, Tf, Usd


class TestSaveValidation(omni.kit.test.AsyncTestCase):
    """Keep opt-in validation behind successful persistence and protect pending transitions."""

    def _coordinator(self, *, transition: bool = False) -> SaveCoordinator:
        coordinator = SaveCoordinator.__new__(SaveCoordinator)
        self.stage = Mock()
        self.stage.GetRootLayer.return_value.realPath = "fixture.usda"
        self.context = Mock()
        self.context.get_stage.return_value = self.stage
        coordinator._stage = self.stage
        coordinator._context = self.context
        coordinator._alive = True
        coordinator._post_save_task = None
        coordinator._post_save_serial = 0
        coordinator._stage_revision = 1
        coordinator._finalizing_save = False
        coordinator._native_save = Mock()
        coordinator._save_before_transition = transition
        coordinator._validation_section = Mock()
        coordinator._validation_section.browsing_report = False
        coordinator._validation_section.snapshot.return_value = SavedValidationRequest("Props", "1.0.0", "report.json")
        coordinator._notify_validation = Mock()
        return coordinator

    def _api(self, worker: AsyncMock) -> SimpleNamespace:
        return SimpleNamespace(
            start_saved_asset_validation=worker, default_report_uri=lambda uri: uri + ".simready-validation.json"
        )

    async def test_transition_waits_for_native_completion_and_runs_headless_validation(self) -> None:
        """No validation occurs until native writes finish, then the original completion hook waits for the report."""
        coordinator = self._coordinator(transition=True)
        pending = asyncio.get_running_loop().create_future()
        events = []

        async def run(*args: object, **kwargs: object) -> object:
            events.append("validation")
            await pending
            events.append("report saved")
            return SimpleNamespace(error="", report_error="", report_uri="report.json")

        api = self._api(AsyncMock(side_effect=run))
        with patch("isaacsim.asset.transformer.ui.save_review._load_validation_api", return_value=api):
            native = coordinator._native_save
            coordinator._finish_file_save()
            api.start_saved_asset_validation.assert_not_awaited()
            native.assert_called_once()
            self.assertTrue(native.call_args.kwargs["reviewed"])
            hook = native.call_args.kwargs["after_save"]
            task = asyncio.ensure_future(hook(True, "saved"))
            await asyncio.sleep(0)
            self.assertFalse(task.done())
            api.start_saved_asset_validation.assert_awaited_once_with(
                "fixture.usda", "Props", "1.0.0", show_results=False, report_uri="report.json"
            )
            pending.set_result(None)
            await task
            self.assertEqual(["validation", "report saved"], events)
            self.assertFalse(coordinator._finalizing_save)

    async def test_ordinary_save_preserves_unchecked_layers_and_shows_results(self) -> None:
        """An ordinary selective save validates its persisted result without invoking a broad native layer save."""
        coordinator = self._coordinator()
        native = coordinator._native_save
        worker = AsyncMock(return_value=SimpleNamespace(error="", report_error="", report_uri="report.json"))
        with patch("isaacsim.asset.transformer.ui.save_review._load_validation_api", return_value=self._api(worker)):
            coordinator._finish_file_save()
            task = coordinator._post_save_task
            await task
        native.assert_not_called()
        worker.assert_awaited_once_with("fixture.usda", "Props", "1.0.0", show_results=True, report_uri="report.json")

    async def test_failed_native_save_cleans_up_without_validation(self) -> None:
        """A failed final write can be retried and never validates or persists a misleading report."""
        coordinator = self._coordinator(transition=True)
        native = coordinator._native_save
        worker = AsyncMock()
        with patch("isaacsim.asset.transformer.ui.save_review._load_validation_api", return_value=self._api(worker)):
            coordinator._finish_file_save()
            await native.call_args.kwargs["after_save"](False, "write failed")
        worker.assert_not_awaited()
        self.assertFalse(coordinator._finalizing_save)

    async def test_disabled_optional_validator_never_breaks_successful_save(self) -> None:
        """An unavailable optional extension reports the omission and allows successful completion."""
        coordinator = self._coordinator(transition=True)
        native = coordinator._native_save
        with patch("isaacsim.asset.transformer.ui.save_review._load_validation_api", return_value=None):
            coordinator._finish_file_save()
            await native.call_args.kwargs["after_save"](True, "saved")
        self.assertFalse(coordinator._finalizing_save)
        self.assertIn("no report", coordinator._notify_validation.call_args.args[0])

    async def test_busy_validator_reports_without_replacing_an_existing_job(self) -> None:
        """A busy ordinary results window does not silently replace the running validation."""
        coordinator = self._coordinator()
        api = self._api(Mock(side_effect=RuntimeError("already running")))
        with patch("isaacsim.asset.transformer.ui.save_review._load_validation_api", return_value=api):
            coordinator._finish_file_save()
            await coordinator._post_save_task
        self.assertFalse(coordinator._finalizing_save)
        self.assertIn("already running", coordinator._notify_validation.call_args.args[0])

    async def test_stage_change_cancels_pending_validation_and_suppresses_stale_completion(self) -> None:
        """A replaced stage cancels its worker promptly instead of resuming an obsolete transition."""
        coordinator = self._coordinator(transition=True)
        native = coordinator._native_save
        pending = asyncio.get_running_loop().create_future()

        async def run(*args: object, **kwargs: object) -> object:
            return await pending

        with patch(
            "isaacsim.asset.transformer.ui.save_review._load_validation_api",
            return_value=self._api(AsyncMock(side_effect=run)),
        ):
            coordinator._finish_file_save()
            task = asyncio.ensure_future(native.call_args.kwargs["after_save"](True, "saved"))
            await asyncio.sleep(0)
            self.context.get_stage.return_value = Mock()
            coordinator._cancel_post_save()
            with self.assertRaises(asyncio.CancelledError):
                await task
        self.assertTrue(pending.cancelled())

    async def test_partial_save_defers_validation_until_one_successful_retry(self) -> None:
        """Partial and recovery-pending results never validate; final retry commits the frozen request once."""
        coordinator = self._coordinator()
        coordinator._dialog = Mock()
        coordinator._close_picker = Mock()
        coordinator._close_profile_picker = Mock()
        coordinator._close_dialog = Mock()
        coordinator._update_pending_edit = Mock()
        coordinator._save_attention_layers = Mock(return_value=())
        worker = AsyncMock(return_value=SimpleNamespace(error="", report_error="", report_uri="report.json"))
        with patch("isaacsim.asset.transformer.ui.save_review._load_validation_api", return_value=self._api(worker)):
            coordinator._finish_save_result(
                SimpleNamespace(persisted=("root.usda",), failed=("physics.usda",), recovery=object(), checkpoint=None)
            )
            worker.assert_not_awaited()
            coordinator._finish_save_result(
                SimpleNamespace(persisted=("physics.usda",), failed=(), recovery=None, checkpoint=None)
            )
            await coordinator._post_save_task
            worker.assert_awaited_once()

    async def test_viewport_relationship_notices_preserve_validation_but_authoring_edits_cancel(self) -> None:
        """Only Kit viewport relationships are harmless; asset and other render edits retain cancellation."""
        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim("/Asset")
        product = stage.DefinePrim("/Render/OmniverseKit/HydraTextures/Viewport", "RenderProduct")
        camera = product.CreateRelationship("camera")
        camera.SetTargets(["/Camera0"])
        variables = product.CreateRelationship("orderedVars")
        variables.SetTargets(["/Render/Vars/Color"])
        sibling = stage.DefinePrim("/Render/UserProduct", "RenderProduct").CreateRelationship("camera")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            camera.SetTargets(["/Camera0"])
            variables.SetTargets(["/Render/Vars/Color"])
            user = stage.GetPrimAtPath("/Asset").CreateAttribute("value", Sdf.ValueTypeNames.String)
        coordinator = self._coordinator()
        coordinator._stage = stage
        coordinator._preparing = False
        coordinator._cancel_bulk = Mock()
        notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, coordinator._on_usd_notice, stage)
        try:
            for kind in ("camera", "orderedVars", "user", "mixed", "other_property", "sibling", "prim_resync"):
                pending = asyncio.get_running_loop().create_future()
                coordinator._post_save_task = pending
                coordinator._finalizing_save = True
                revision = coordinator._stage_revision
                with Usd.EditContext(stage, stage.GetSessionLayer()):
                    if kind == "camera":
                        camera.SetTargets(["/Camera1"])
                    elif kind == "orderedVars":
                        variables.SetTargets(["/Render/Vars/Depth"])
                    elif kind == "user":
                        user.Set("user edit")
                    elif kind == "mixed":
                        with Sdf.ChangeBlock():
                            camera.SetTargets(["/Camera2"])
                            user.Set("mixed edit")
                    elif kind == "other_property":
                        product.CreateAttribute("productName", Sdf.ValueTypeNames.Token).Set("user render")
                    elif kind == "sibling":
                        sibling.SetTargets(["/Camera3"])
                    else:
                        stage.DefinePrim("/Render/OmniverseKit/HydraTextures/NewProduct", "RenderProduct")
                if kind in {"camera", "orderedVars"}:
                    self.assertFalse(pending.cancelled())
                    self.assertEqual(revision, coordinator._stage_revision)
                    pending.cancel()
                else:
                    self.assertTrue(pending.cancelled(), kind)
                    self.assertGreater(coordinator._stage_revision, revision)
        finally:
            notice.Revoke()
            coordinator._cancel_post_save()

    def test_unavailable_validator_builds_disabled_controls_without_import_failure(self) -> None:
        """An absent optional validator leaves review usable with an explicit disabled hint."""
        section = SaveValidationSection()
        frame = ui.Frame()
        try:
            section.reset("fixture.usda")
            with patch("isaacsim.asset.transformer.ui.save_validation._load_validation_api", return_value=None):
                with frame:
                    section.build()
            self.assertIsNone(section._selector)
            self.assertIsNone(section.snapshot())
        finally:
            section.destroy()
            frame.clear()

    def test_empty_profile_catalog_disables_opt_in_with_explicit_hint(self) -> None:
        """Excluding every profile cannot leave a checked intent silently ignored."""
        section = SaveValidationSection()
        frame = ui.Frame()
        section.reset("fixture.usda")
        api = SimpleNamespace(ProfileCatalog=lambda: SimpleNamespace(ids=()), ProfileSelector=Mock())
        try:
            with patch("isaacsim.asset.transformer.ui.save_validation._load_validation_api", return_value=api):
                with frame:
                    section.build()
            api.ProfileSelector.assert_not_called()
            self.assertFalse(section.enabled_model.as_bool)
            self.assertIsNone(section.snapshot())
        finally:
            section.destroy()
            frame.clear()

    def test_report_browse_consumes_repeated_save_without_replacing_transition(self) -> None:
        """A hidden modal review keeps its original pending operation while the file picker owns input."""
        coordinator = self._coordinator(transition=True)
        coordinator._validation_section.browsing_report = True
        original = coordinator._native_save
        self.assertTrue(coordinator._on_save())
        self.assertTrue(coordinator._on_file_save(Mock(), False))
        self.assertIs(original, coordinator._native_save)
        self.assertTrue(coordinator._save_before_transition)

    async def test_modal_host_profile_search_outside_escape_selection_and_cleanup(self) -> None:
        """The real modal host accepts focused typing and dismisses safely through every UI exit."""
        host = ui.Window(
            "Validation modal test", width=720, height=480, position_x=80, position_y=90, flags=ui.WINDOW_FLAGS_MODAL
        )
        section = SaveValidationSection()
        section.reset("fixture.usda")
        try:
            with host.frame:
                with ui.VStack():
                    # Keep the outside target above the selector so the popup, which opens below
                    # the field and grows with the profile catalog, can never cover it.
                    outside = ui.Button("Outside profile search", height=24)
                    section.build(host)
                    ui.Spacer(height=170)
            for _ in range(5):
                await omni.kit.app.get_app().next_update_async()
            await ui_test.find("Validation modal test//Frame/**/CheckBox[*].identifier=='save_validate_asset'").click()
            selector = section._selector
            original = selector.selection
            await ui_test.WidgetRef(selector.field, "", host).click()
            for _ in range(6):
                await omni.kit.app.get_app().next_update_async()
            picker = selector.picker
            self.assertTrue(picker.visible)
            await ui_test.input.emulate_char_press("r")
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            self.assertEqual("r", picker._query_model.as_string)
            await ui_test.input.emulate_keyboard_press(carb.input.KeyboardInput.ESCAPE, human_delay_speed=1)
            self.assertFalse(picker.visible)
            self.assertIsNone(picker._mouse_subscription)
            self.assertEqual(original, selector.selection)
            await ui_test.WidgetRef(selector.field, "", host).click()
            for _ in range(6):
                await omni.kit.app.get_app().next_update_async()
            picker = selector.picker
            point_x = outside.screen_position_x + outside.computed_width / 2
            point_y = outside.screen_position_y + outside.computed_height / 2
            self.assertFalse(
                picker.position_x <= point_x <= picker.position_x + picker.width
                and picker.position_y <= point_y <= picker.position_y + picker.height
            )
            await ui_test.WidgetRef(outside, "", host).click()
            self.assertFalse(picker.visible)
            self.assertIsNone(picker._mouse_subscription)
            self.assertEqual(original, selector.selection)
            await ui_test.WidgetRef(selector.field, "", host).click()
            for _ in range(6):
                await omni.kit.app.get_app().next_update_async()
            picker = selector.picker
            await ui_test.WidgetRef(picker._query_field, "", picker).input(
                "props", clear_before_input=True, end_key=carb.input.KeyboardInput.TAB
            )
            await ui_test.human_delay(3)
            await ui_test.WidgetRef(picker._row_buttons["Robotics-Prop"], "", picker).click()
            self.assertEqual("Robotics-Prop", section.snapshot().profile_id)
            self.assertIsNone(picker._mouse_subscription)
            await ui_test.WidgetRef(selector.field, "", host).click()
            for _ in range(6):
                await omni.kit.app.get_app().next_update_async()
            picker = selector.picker
            section.enabled_model.set_value(False)
            self.assertFalse(picker.visible)
            self.assertIsNone(picker._mouse_subscription)
            self.assertIsNone(section.snapshot())
        finally:
            section.destroy()
            host.destroy()

    def test_report_default_uses_available_provider_and_recovers_during_review(self) -> None:
        """Unavailable and anonymous assets stay empty; an enabled provider owns default naming."""
        section = SaveValidationSection()
        frame = ui.Frame()
        selector = Mock()
        selector.selection = SimpleNamespace(profile_id="profile", version="1.0.0")
        api = SimpleNamespace(
            ProfileCatalog=lambda: SimpleNamespace(ids=("profile",)),
            ProfileSelector=Mock(return_value=selector),
            default_report_uri=Mock(return_value="./reports/provider-default.json"),
        )
        try:
            with patch("isaacsim.asset.transformer.ui.save_validation._load_validation_api", return_value=None):
                section.reset("fixture.usda")
                self.assertEqual("", section.report_model.as_string)
                self.assertIsNone(section.snapshot())
            with patch("isaacsim.asset.transformer.ui.save_validation._load_validation_api", return_value=api):
                with frame:
                    section.build()
                self.assertEqual("./reports/provider-default.json", section.report_model.as_string)
                section.report_model.set_value("")
                section._on_report_end_edit(section.report_model)
                self.assertEqual("./reports/provider-default.json", section.report_model.as_string)
                self.assertFalse(section._report_edited)
                api.default_report_uri.assert_called_with("fixture.usda")
                api.default_report_uri.reset_mock()
                section.reset("anon:stage.usda")
                self.assertEqual("", section.report_model.as_string)
                section._on_report_end_edit(section.report_model)
                api.default_report_uri.assert_not_called()
        finally:
            section.destroy()
            frame.clear()

    async def test_report_browse_initializes_local_directory_and_applies_without_extra_navigation(self) -> None:
        """Native Apply uses the report's folder after the modal review yields input to the picker."""
        host = ui.Window(
            "Report browse modal test", width=720, height=280, position_x=80, position_y=90, flags=ui.WINDOW_FLAGS_MODAL
        )
        section = SaveValidationSection()
        with tempfile.TemporaryDirectory() as directory:
            asset = Path(directory) / "fixture.usda"
            section.reset(str(asset))
            expected = str(asset) + ".simready-validation.json"
            try:
                with host.frame:
                    section.build(host)
                for _ in range(5):
                    await omni.kit.app.get_app().next_update_async()
                await ui_test.find(
                    "Report browse modal test//Frame/**/CheckBox[*].identifier=='save_validate_asset'"
                ).click()
                await ui_test.find(
                    "Report browse modal test//Frame/**/Button[*].identifier=='save_validation_report_browse'"
                ).click()
                for _ in range(30):
                    await omni.kit.app.get_app().next_update_async()
                picker = section._report_picker
                self.assertIsNotNone(picker)
                self.assertFalse(host.visible)
                self.assertEqual(Path(directory), Path(picker.get_current_directory()))
                self.assertEqual(Path(expected).name, picker.get_filename())
                await ui_test.WidgetRef(picker._widget._file_bar._apply_button, "", picker._window).click()
                for _ in range(5):
                    await omni.kit.app.get_app().next_update_async()
                self.assertIsNone(section._report_picker)
                self.assertTrue(host.visible)
                self.assertEqual(Path(expected), Path(section.report_model.as_string))
            finally:
                section.destroy()
                host.destroy()
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()

    def test_validation_controls_default_off_and_empty_report_resets_visibly(self) -> None:
        """Every review is opt-in and an empty custom path visibly restores the asset-local default."""
        section = SaveValidationSection()
        try:
            section.reset("fixture.usda")
            self.assertFalse(section.enabled_model.as_bool)
            self.assertEqual("fixture.usda.simready-validation.json", section.report_model.as_string)
            section.report_model.set_value("")
            section._on_report_end_edit(section.report_model)
            self.assertEqual("fixture.usda.simready-validation.json", section.report_model.as_string)
            self.assertFalse(section._report_edited)
        finally:
            section.destroy()

    def test_robot_default_preserves_explicit_profile_across_review_rebuilds(self) -> None:
        """The Save selector starts with Robot Assets and keeps a committed Props choice on rebuild."""
        section = SaveValidationSection()
        frame = ui.Frame()
        try:
            section.reset("fixture.usda")
            with frame:
                section.build()
            self.assertEqual("Robot-Body", section._selector.selection.profile_id)
            section._selector.select("Robotics-Prop")
            frame.clear()
            with frame:
                section.build()
            self.assertEqual("Robotics-Prop", section._selector.selection.profile_id)
        finally:
            section.destroy()
            frame.clear()
