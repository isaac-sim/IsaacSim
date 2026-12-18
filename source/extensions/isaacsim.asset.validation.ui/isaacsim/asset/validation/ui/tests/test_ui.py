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

"""UI smoke tests for profile validation."""

import asyncio
from types import SimpleNamespace
from unittest.mock import Mock, patch

import carb.input
import omni.kit.app
import omni.kit.ui_test as ui_test
import omni.ui as ui
import omni.usd
from isaacsim.asset.validation.ui.controller import RequirementResult, RequirementStatus
from isaacsim.asset.validation.ui.profile_picker import ProfilePicker
from isaacsim.asset.validation.ui.profile_resolver import ProfileResolutionError
from isaacsim.asset.validation.ui.profile_selector import (
    ProfileSelector,
    _filtered_profile_ids,
    _pretty_profile_name,
    _profile_name_overrides,
)
from isaacsim.asset.validation.ui.result_model import FindingItem, RequirementItem
from isaacsim.asset.validation.ui.window import (
    WINDOW_TITLE,
    SimReadyValidationWindow,
    _requirement_docs_url,
)
from isaacsim.test.utils import MenuUITestCase
from omni.asset_validator.core import Issue, IssueSeverity


class TestSimReadyValidationUI(MenuUITestCase):
    """Verify that the validation workflow controls are available."""

    async def setUp(self) -> None:
        """Open the profile validation window."""
        await super().setUp()
        self.window = SimReadyValidationWindow()
        await ui_test.human_delay(50)

    async def tearDown(self) -> None:
        """Destroy the profile validation window."""
        self.window.destroy()
        await super().tearDown()

    async def test_saved_failure_results_preserve_report_metadata_on_manual_export(self) -> None:
        """A worker failure remains an explicit error and manual export preserves the original report."""
        from isaacsim.asset.validation.ui.saved_validation import _failure_report

        report = _failure_report("fixture.usda", "Robotics-Prop", "5.0.0", "worker failed")
        self.window.reserve_saved_validation("fixture.usda", "Robotics-Prop", "5.0.0")
        self.window.complete_saved_validation(report, "worker failed")
        self.assertEqual("worker failed", self.window._controller.error_message)
        self.assertFalse(self.window.is_validating)
        self.assertIs(report, self.window._build_report())
        self.assertEqual("error", self.window._build_report()["run"]["status"])

    async def test_saved_reservation_resolves_and_applies_each_profile_once(self) -> None:
        """Changed and repeated selections reserve once and reset prior optional choices."""
        selector = self.window._profile_selector
        initial_id = selector.selection.profile_id
        different_id = next(profile_id for profile_id in selector.catalog.ids if profile_id != initial_id)
        for profile_id in (different_id, different_id):
            self.window._controller.running = False
            self.window._controller.selected_optional_features.add("previous-profile-feature")
            version = selector.catalog.resolver.versions(profile_id)[0]
            with (
                patch.object(self.window._resolver, "resolve", wraps=self.window._resolver.resolve) as resolve,
                patch.object(
                    self.window._controller, "set_profile", wraps=self.window._controller.set_profile
                ) as apply,
            ):
                self.window.reserve_saved_validation("fixture.usda", profile_id, version)
                resolve.assert_called_once_with(profile_id, version)
                apply.assert_called_once()
            self.assertEqual(profile_id, selector.selection.profile_id)
            self.assertFalse(self.window._controller.selected_optional_features)
            self.assertTrue(self.window.is_validating)

    async def test_saved_reservation_resolution_failure_preserves_configuration(self) -> None:
        """An invalid requested profile leaves the previous asset, profile, and selector intact."""
        before_selection = self.window._profile_selector.selection
        before_profile = self.window._controller.profile
        before_asset = self.window._controller.asset
        before_source = self.window._source_model.as_string
        with patch.object(self.window._resolver, "resolve", side_effect=ProfileResolutionError("missing profile")):
            with self.assertRaisesRegex(ProfileResolutionError, "missing profile"):
                self.window.reserve_saved_validation("replacement.usda", "missing", "1.0.0")
        self.assertEqual(before_selection, self.window._profile_selector.selection)
        self.assertIs(before_profile, self.window._controller.profile)
        self.assertIs(before_asset, self.window._controller.asset)
        self.assertEqual(before_source, self.window._source_model.as_string)
        self.assertFalse(self.window.is_validating)

    async def test_owned_file_pickers_close_reentrantly_and_retire_after_callback(self) -> None:
        """A hide callback can close again safely without destroying its own active dialog."""
        for attribute in ("_file_picker", "_report_picker"):
            picker = Mock()
            setattr(self.window, attribute, picker)
            picker.hide.side_effect = lambda attribute=attribute: self.window._close_picker(attribute)
            self.window._close_picker(attribute)
            self.window._close_picker(attribute)
            self.assertIsNone(getattr(self.window, attribute))
            picker.hide.assert_called_once()
            picker.destroy.assert_not_called()
            await omni.kit.app.get_app().next_update_async()
            await omni.kit.app.get_app().next_update_async()
            picker.destroy.assert_called_once()

    async def test_builds_profile_validation_controls(self) -> None:
        """Build asset, profile, command, and result controls."""
        for widget, identifier in (
            (self.window._profile_selector.field, "simready_profile"),
            (self.window._profile_selector.version_combo, "simready_version"),
            (self.window._validate_button, "simready_validate"),
            (self.window._results_tree, "simready_validation_results"),
            (self.window._export_button, "simready_export_report"),
        ):
            self.assertEqual(identifier, widget.identifier)
        self.assertIn("Robot-Body", self.window._resolver.profile_ids)
        self.assertEqual(
            {"Asset-Optimization", "Robot-Assembly", "Robot-Body", "Robot-Gripper", "Robotics-Prop"},
            set(self.window._profile_catalog.ids),
        )

    async def test_default_geometry_and_robot_profile_fit_the_application(self) -> None:
        """A newly restored floating window fits the app and starts with Robot Assets."""
        width = ui.Workspace.get_main_window_width()
        height = ui.Workspace.get_main_window_height()
        self.assertGreater(width, 0)
        self.assertGreater(height, 0)
        self.assertGreaterEqual(self.window.position_x, 0)
        self.assertGreaterEqual(self.window.position_y, 0)
        self.assertLessEqual(self.window.position_x + self.window.width, width)
        self.assertLessEqual(self.window.position_y + self.window.height + 24, height)
        self.assertEqual("Robot-Body", self.window._profile_selector.selection.profile_id)
        self.assertEqual("Robot-Body", self.window._controller.profile.definition.profile_id)
        self.window.width = 950
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertEqual(950, self.window.width)

    async def test_selector_falls_back_when_robot_is_excluded(self) -> None:
        """Filtered catalogs retain their first permitted profile without overriding explicit selection."""
        frame = ui.Frame()
        selector = None
        try:
            catalog = SimpleNamespace(ids=("Robotics-Prop",), labels=("Props",), resolver=self.window._resolver)
            with frame:
                selector = ProfileSelector(catalog=catalog)
            self.assertEqual("Robotics-Prop", selector.selection.profile_id)
            self.window._profile_selector.select("Robotics-Prop")
            self.assertEqual("Robotics-Prop", self.window._controller.profile.definition.profile_id)
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            self.assertEqual("Validate Props", self.window._validate_button.text)
        finally:
            if selector is not None:
                selector.destroy()
            frame.clear()

    async def test_profile_switch_refreshes_summary_while_optional_frame_is_hidden(self) -> None:
        """Hidden optional controls cannot retain another profile's feature counts."""
        robot_summary = self.window._feature_summary_model.as_string
        self.assertTrue(self.window._optional_frame.visible)
        self.window._profile_selector.select("Asset-Optimization")
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertEqual("4 required feature(s), 0 optional feature(s)", self.window._feature_summary_model.as_string)
        self.assertFalse(self.window._optional_frame.visible)
        self.window._profile_selector.select("Robot-Body")
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertEqual(robot_summary, self.window._feature_summary_model.as_string)
        self.assertTrue(self.window._optional_frame.visible)

    async def test_formats_and_filters_profile_names(self) -> None:
        """Display readable labels while preserving configured profile IDs."""
        overrides = _profile_name_overrides({"Robot-Body-Isaac": "Robot Assets", "Prop-Robotics-Isaac": "Props"})
        self.assertEqual("Prop Robotics (Isaac)", _pretty_profile_name("Prop-Robotics-Isaac"))
        self.assertEqual("Robot Assets", _pretty_profile_name("Robot-Body-Isaac", overrides))
        self.assertEqual("Props", _pretty_profile_name("Prop-Robotics-Isaac", overrides))
        self.assertEqual(
            ("Robot-Body-Isaac",),
            _filtered_profile_ids(
                ("Robot-Body-Isaac", "Prop-Robotics-Isaac"),
                ["Prop-Robotics-Isaac", "Missing-Profile"],
            ),
        )
        self.assertEqual(
            ("Robot-Body-Isaac", "Prop-Robotics-Isaac"),
            _filtered_profile_ids(("Robot-Body-Isaac", "Prop-Robotics-Isaac"), []),
        )

    async def _open_profile_search(self) -> None:
        """Open the attached popup through the actual profile field."""
        await ui_test.WidgetRef(self.window._profile_selector.field, "", self.window).click()
        await ui_test.human_delay(3)
        self.assertIsNotNone(self.window._profile_selector.picker)
        self.assertTrue(self.window._profile_selector.picker.visible)

    async def test_searches_profiles_and_selects_result(self) -> None:
        """Filter readable labels and select a result without changing configuration while typing."""
        profile = self.window._controller.profile
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        self.assertEqual(set(self.window._profile_catalog.ids), {entry[0] for entry in picker._matches})
        await ui_test.WidgetRef(picker._query_field, "", picker).input(
            "rObOt aSsEtS", clear_before_input=True, end_key=carb.input.KeyboardInput.TAB
        )
        await ui_test.human_delay(3)
        self.assertEqual((("Robot-Body", "Robot Assets"),), picker._matches)
        self.assertIs(profile, self.window._controller.profile)
        await ui_test.WidgetRef(picker._row_buttons["Robot-Body"], "", picker).click()
        self.assertFalse(picker.visible)
        self.assertEqual("Robot-Body", self.window._profile_selector.selection.profile_id)
        self.assertEqual("Robot Assets", self.window._profile_selector.field.model.as_string)
        self.assertEqual(22, self.window._profile_selector.version_combo.computed_height)

    async def test_searches_profile_ids_and_handles_no_matches(self) -> None:
        """Match profile IDs, show an empty state, and restore every allowed result for an empty query."""
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        picker._query_model.set_value("robot-body")
        self.assertEqual((("Robot-Body", "Robot Assets"),), picker._matches)
        picker._query_model.set_value("no-such-profile")
        await ui_test.human_delay(2)
        self.assertEqual((), picker._matches)
        self.assertFalse(picker._row_buttons)
        picker._query_model.set_value("")
        self.assertEqual(len(self.window._profile_catalog.ids), len(picker._matches))

    async def test_outside_click_and_escape_preserve_profile(self) -> None:
        """Discard transient search on an outside click, Escape, or external dismissal."""
        profile = self.window._controller.profile
        label = self.window._profile_selector.field.model.as_string
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        picker._query_model.set_value("Robot")
        await ui_test.WidgetRef(self.window._source_field, "", self.window).click()
        await ui_test.human_delay(3)
        self.assertFalse(picker.visible)
        self.assertIs(profile, self.window._controller.profile)
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        self.assertEqual("", picker._query_model.as_string)
        await ui_test.input.emulate_keyboard_press(carb.input.KeyboardInput.ESCAPE, human_delay_speed=1)
        self.assertFalse(picker.visible)
        self.assertIs(profile, self.window._controller.profile)
        self.assertEqual(label, self.window._profile_selector.field.model.as_string)
        await self._open_profile_search()
        self.window._profile_selector.picker.visible = False
        self.assertIsNone(self.window._profile_selector.picker._query_subscription)
        self.assertIs(profile, self.window._controller.profile)

    async def test_popup_overlays_anchor_and_tracks_available_space(self) -> None:
        """Align the search with the field, compact short lists, and clamp near viewport edges."""
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        field = self.window._profile_selector.field
        self.assertAlmostEqual(field.screen_position_x, picker._query_field.screen_position_x, delta=2)
        self.assertAlmostEqual(field.screen_position_y, picker._query_field.screen_position_y, delta=2)
        self.assertEqual(min(5, len(picker._matches)) * 48 + 32, picker.height)
        self.assertAlmostEqual(field.computed_width + 8, picker.width, delta=1)
        self.assertAlmostEqual(
            self.window._profile_selector.search_icon.screen_position_x,
            picker._query_search_icon.screen_position_x,
            delta=1,
        )
        self.assertAlmostEqual(
            self.window._profile_selector.search_icon.screen_position_y,
            picker._query_search_icon.screen_position_y,
            delta=1,
        )
        self.assertIsNotNone(picker._selection_icon)
        self.assertEqual(0xFFFFFFFF, picker._selection_icon.style["color"])

        picker._anchor_geometry = (
            ui.Workspace.get_main_window_width() - 100,
            ui.Workspace.get_main_window_height() - 30,
            field.computed_width,
            22,
        )
        picker._resize_and_position()
        self.assertLess(picker.position_y, picker._anchor_geometry[1])
        self.assertLessEqual(picker.position_x + picker.width, ui.Workspace.get_main_window_width())
        self.assertLessEqual(picker.position_y + picker.height, ui.Workspace.get_main_window_height())

    async def test_parent_movement_dismisses_profile_popup(self) -> None:
        """Close an open search when moving its parent would detach the popup from the field."""
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        self.window.setPosition(self.window.position_x + 30, self.window.position_y + 30)
        await ui_test.human_delay(4)
        self.assertFalse(picker.visible)
        self.assertIsNone(picker._anchor_subscription)

    async def test_keyboard_selects_search_result(self) -> None:
        """Focus search on open and commit its matching result with Enter."""
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        await ui_test.input.emulate_char_press("r")
        await ui_test.human_delay(3)
        self.assertEqual("r", picker._query_model.as_string.casefold())
        await ui_test.WidgetRef(picker._query_field, "", picker).input(
            "Robot Assets", clear_before_input=True, end_key=carb.input.KeyboardInput.TAB
        )
        await ui_test.input.emulate_keyboard_press(carb.input.KeyboardInput.ENTER, human_delay_speed=1)
        self.assertFalse(picker.visible)
        self.assertEqual("Robot-Body", self.window._profile_selector.selection.profile_id)

    async def test_arrow_navigation_scrolls_highlight_into_view(self) -> None:
        """Keep keyboard-selected results visible in a bounded popup before Enter commits."""
        select = Mock()
        picker = ProfilePicker(
            tuple((f"id-{index}", f"Profile {index}") for index in range(12)),
            None,
            select,
            self.window._profile_selector.field,
        )
        try:
            await ui_test.human_delay(4)
            for _ in range(8):
                await ui_test.input.emulate_keyboard_press(carb.input.KeyboardInput.DOWN, human_delay_speed=1)
            self.assertEqual(8, picker._highlighted)
            self.assertGreater(picker._scroll_frame.scroll_y, 0)
            row = picker._row_buttons["id-8"]
            self.assertGreaterEqual(row.screen_position_y, picker._scroll_frame.screen_position_y - 1)
            self.assertLessEqual(
                row.screen_position_y + row.computed_height,
                picker._scroll_frame.screen_position_y + picker._scroll_frame.computed_height + 1,
            )
            picker._query_model.set_value("id-1")
            await ui_test.human_delay(3)
            self.assertEqual(0, picker._scroll_frame.scroll_y)
            self.assertEqual(0, picker._highlighted)
            await ui_test.input.emulate_keyboard_press(carb.input.KeyboardInput.ENTER, human_delay_speed=1)
            select.assert_called_once_with("id-1")
        finally:
            picker.destroy()

    async def test_destroys_profile_picker_resources(self) -> None:
        """Release the popup callback, query subscription, and focus task on owner shutdown."""
        await self._open_profile_search()
        picker = self.window._profile_selector.picker
        self.window._close_profile_picker()
        self.assertIsNone(self.window._profile_selector.picker)
        self.assertIsNone(picker._select_fn)
        self.assertIsNone(picker._query_subscription)
        self.assertIsNone(picker._focus_task)
        self.assertIsNone(picker._anchor_subscription)

    async def test_switches_source_with_checkbox_and_path_edit(self) -> None:
        """Commit edited asset paths and switch back to the current USD stage."""
        await omni.usd.get_context().new_stage_async()
        self.window._use_current_stage()
        field = ui_test.WidgetRef(self.window._source_field, "", self.window)
        await field.input("C:/assets/robot.usda", clear_before_input=True)
        await ui_test.human_delay(2)
        self.assertFalse(self.window._use_stage_model.as_bool)
        self.assertEqual("C:/assets/robot.usda", self.window._controller.asset)
        checkbox = ui_test.WidgetRef(self.window._stage_checkbox, "", self.window)
        await checkbox.click()
        self.assertTrue(self.window._use_stage_model.as_bool)
        self.assertIs(omni.usd.get_context().get_stage(), self.window._controller.asset)

    async def test_clears_details_when_results_reset(self) -> None:
        """Prevent old requirement details and fix actions from surviving a reset."""
        result = RequirementResult(
            feature_id="fixture",
            feature_name="Fixture",
            optional_feature=False,
            code="T.001",
            name="Test requirement",
            guidance="",
            documentation_path="",
            category="",
            rule_name="",
            status=RequirementStatus.PASS,
            issues=(),
        )
        self.window._controller.results = (result,)
        self.window._on_controller_changed()
        self.window._on_selection_changed([RequirementItem(result)])
        self.assertIs(result, self.window._selected_result)
        self.window._controller.set_asset(None)
        self.assertIsNone(self.window._selected_result)
        self.assertIsNone(self.window._selected_issue)
        self.assertFalse(self.window._can_apply_fix())

    async def test_apply_fix_is_disabled_for_finding_without_fix(self) -> None:
        """Show a visibly disabled Apply Fix action for a finding without a suggestion."""
        await omni.usd.get_context().new_stage_async()
        self.window._use_current_stage()
        issue = Issue(message="No automatic fix", severity=IssueSeverity.FAILURE)
        result = RequirementResult(
            feature_id="fixture",
            feature_name="Fixture",
            optional_feature=False,
            code="T.001",
            name="Test requirement",
            guidance="",
            documentation_path="",
            category="",
            rule_name="",
            status=RequirementStatus.FAIL,
            issues=(issue,),
        )
        self.window._on_selection_changed([FindingItem(issue, RequirementItem(result))])
        await ui_test.human_delay(2)
        button = ui_test.find(f"{WINDOW_TITLE}//Frame/**/Button[*].identifier=='simready_apply_fix'")
        self.assertIsNotNone(button)
        self.assertEqual("Apply Fix", button.widget.text)
        self.assertFalse(button.widget.enabled)
        self.assertEqual("apply_fix_disabled", button.widget.name)
        self.window._confirm_fix()
        self.assertIsNone(self.window._confirm_dialog)

    async def test_validation_states_and_cancel_icon(self) -> None:
        """Keep Validate disabled while the progress panel and its cancel icon are shown."""
        self.assertTrue(self.window._idle_panel.visible)
        self.assertFalse(self.window._progress_row.visible)
        self.assertFalse(self.window._counts_panel.visible)
        self.window._controller.running = True
        self.window._controller.progress = 0.7
        pending = asyncio.get_running_loop().create_future()
        self.window._controller._task = pending
        self.window._on_controller_changed()
        self.assertFalse(self.window._configuration_card.enabled)
        await ui_test.WidgetRef(self.window._profile_selector.field, "", self.window).click()
        self.assertIsNone(self.window._profile_selector.picker)
        self.assertTrue(self.window._progress_row.visible)
        self.assertFalse(self.window._idle_panel.visible)
        self.assertFalse(self.window._validate_button.enabled)
        self.assertFalse(self.window._export_button.enabled)
        self.assertEqual("70%", self.window._status_model.as_string)
        await ui_test.human_delay(2)
        self.assertEqual(22, self.window._progress_bar.computed_height)
        self.assertEqual(22, self.window._cancel_button.computed_width)
        self.window._on_validate()
        self.assertFalse(pending.cancelled())
        await ui_test.WidgetRef(self.window._cancel_button, "", self.window).click()
        self.assertTrue(pending.cancelled())
        self.window._controller.running = False
        self.window._controller._task = None
        self.window._controller.set_asset(None)
        self.assertTrue(self.window._idle_panel.visible)
        self.assertFalse(self.window._progress_row.visible)
        self.assertEqual("No Validation", self.window._status_model.as_string)
        self.assertTrue(self.window._configuration_card.enabled)

    async def test_reflows_guidance_when_window_narrows(self) -> None:
        """Wrap requirement guidance within the resized details panel."""
        result = RequirementResult(
            feature_id="fixture",
            feature_name="Fixture",
            optional_feature=False,
            code="T.001",
            name="Test requirement",
            guidance="Stage must specify the expected orientation of the stage.",
            documentation_path="",
            category="",
            rule_name="",
            status=RequirementStatus.PASS,
            issues=(),
        )
        self.window._controller.results = (result,)
        self.window._on_controller_changed()
        self.window._on_selection_changed([RequirementItem(result)])
        await ui_test.human_delay(2)
        self.window.width = 1024
        await ui_test.human_delay(4)
        label = self.window._guidance_label
        self.assertEqual(result.guidance, label.text)
        self.assertGreater(label.computed_height, 20)
        self.assertLessEqual(label.computed_width, self.window._details_frame.computed_width)

    async def test_report_export_failure_remains_visible_after_completion(self) -> None:
        """Notify the user when an export fails while the completed counts are visible."""
        with patch("isaacsim.asset.validation.ui.window.notification_manager.post_notification") as notify:
            with patch.dict(
                self.window._on_report_path_selected.__func__.__globals__,
                {"write_report": Mock(side_effect=OSError("Read-only target"))},
            ):
                self.window._on_report_path_selected("report.json", "C:/")
        notify.assert_called_once_with("Report export failed: Read-only target", duration=5)

    async def test_requirement_docs_url_includes_capabilities_root(self) -> None:
        """Insert the published capabilities root into requirement documentation URLs."""
        base = "https://docs.omniverse.nvidia.com/kit/docs/asset-requirements/latest"

        self.assertEqual(
            f"{base}/capabilities/core/atomic_asset/requirements/supported-file-types.html",
            _requirement_docs_url("core/atomic_asset/requirements/supported-file-types.html", f"{base}/"),
        )
        self.assertEqual(
            f"{base}/capabilities/core/units/requirements/up-axis-z.html",
            _requirement_docs_url("capabilities/core/units/requirements/up-axis-z.html", base),
        )
        self.assertEqual(base, _requirement_docs_url("", base))
