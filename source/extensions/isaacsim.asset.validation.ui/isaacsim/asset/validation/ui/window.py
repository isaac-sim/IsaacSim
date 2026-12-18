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

"""Dockable window for profile-driven SimReady asset validation."""

from __future__ import annotations

import asyncio
import webbrowser
from collections.abc import Callable
from pathlib import Path
from typing import Any

import carb.eventdispatcher
import carb.input
import carb.settings
import omni.kit.app
import omni.kit.clipboard
import omni.kit.notification_manager as notification_manager
import omni.kit.window.popup_dialog
import omni.ui as ui
import omni.usd
from isaacsim.asset.validation.ui.controller import (
    ReportIssue,
    RequirementResult,
    RequirementStatus,
    ValidationController,
)
from isaacsim.asset.validation.ui.profile_selector import (
    ProfileCatalog,
    ProfileSelection,
    ProfileSelector,
)
from isaacsim.asset.validation.ui.style import (
    BACKGROUND,
    DETAILS,
    GROUP,
    MUTED,
    PANEL,
    STATUS_COLORS,
    STYLE,
    status_icon,
)
from isaacsim.gui.components.style import get_folder_picker_icon_button_style
from omni.asset_validator.core import FixStatus, Issue, IssueSeverity
from omni.kit.window.filepicker import FilePickerDialog
from pxr import Sdf, Usd

from .profile_resolver import ProfileResolutionError, ProfileResolver
from .report import build_report, location_text, write_report
from .result_delegate import ResultsTreeDelegate
from .result_model import FindingItem, RequirementItem, ResultsTreeModel

WINDOW_TITLE = "SimReady Asset Validation"
_DOCS_URL_SETTING = "/exts/isaacsim.asset.validation.ui/docsUrl"
_PROFILE_FILTER_SETTING = "/exts/isaacsim.asset.validation.ui/profileFilter"
_PROFILE_NAMES_SETTING = "/exts/isaacsim.asset.validation.ui/profileNames"
_DOCS_ROOT = "capabilities"
_OPTIONAL_ROW_HEIGHT = 22
_OPTIONAL_ROW_SPACING = 3
_OPTIONAL_VISIBLE_ROWS = 6


def _requirement_docs_url(path: str, base: str) -> str:
    """Build the published documentation URL for a requirement.

    Requirement metadata stores paths relative to a tier ``capabilities`` directory, while the
    published documentation site serves them under a ``capabilities`` root.

    Args:
        path: Requirement documentation path from the requirements registry.
        base: Documentation site base URL.

    Returns:
        Absolute documentation URL, or the base URL when no path is available.
    """
    base = base.rstrip("/")
    relative = path.strip("/")
    if not relative:
        return base
    if not relative.startswith(f"{_DOCS_ROOT}/"):
        relative = f"{_DOCS_ROOT}/{relative}"
    return f"{base}/{relative}"


class ProgressModel(ui.AbstractValueModel):
    """Progress model that renders its value as a percentage."""

    def __init__(self) -> None:
        super().__init__()
        self._value = 0.0

    def set_value(self, value: float) -> None:
        """Set the progress fraction.

        Args:
            value: Progress between 0.0 and 1.0.
        """
        value = float(value)
        if value != self._value:
            self._value = value
            self._value_changed()

    def get_value_as_float(self) -> float:
        """Get the progress fraction.

        Returns:
            Progress between 0.0 and 1.0.
        """
        return self._value

    def get_value_as_string(self) -> str:
        """Get the progress value formatted as a percentage.

        Returns:
            Progress percentage text.
        """
        return f"{self._value * 100:.0f}%"


class SimReadyValidationWindow(ui.Window):
    """Window for selecting a SimReady profile and validating a USD asset."""

    def __init__(self) -> None:
        super().__init__(
            WINDOW_TITLE, width=1100, height=800, visible=True, dockPreference=ui.DockPreference.LEFT_BOTTOM
        )
        self._resolver = ProfileResolver()
        self._controller = ValidationController()
        self._expand_subscription: Any | None = None
        self._unsubscribe: Callable[[], None] | None = None
        self._ui_ready = False
        self._placement_task: asyncio.Task | None = None
        self._file_picker: FilePickerDialog | None = None
        self._confirm_dialog: Any | None = None
        self._selected_result: RequirementResult | None = None
        self._selected_issue: Issue | ReportIssue | None = None
        self._details_width = 0
        self._saved_report: dict[str, Any] | None = None
        self._saved_report_results: tuple[RequirementResult, ...] | None = None
        self._displayed_results: tuple[RequirementResult, ...] | None = None
        self._profile_catalog = ProfileCatalog(self._resolver)
        self._results_model = ResultsTreeModel()
        self._results_delegate = ResultsTreeDelegate()
        self._progress_model = ProgressModel()
        self._status_model = ui.SimpleStringModel("No Validation")
        self._source_model = ui.SimpleStringModel("")
        self._use_stage_model = ui.SimpleBoolModel(True)
        self._feature_summary_model = ui.SimpleStringModel("")
        self._count_models = {status: ui.SimpleStringModel(f"{status.value}: 0") for status in RequirementStatus}
        self._search_model = ui.SimpleStringModel("")
        self._failures_model = ui.SimpleBoolModel(False)
        self._actionable_model = ui.SimpleBoolModel(False)
        self._optional_models: dict[str, ui.SimpleBoolModel] = {}
        self._optional_subscriptions: list[Any] = []
        self._label_subscriptions: list[Any] = []
        self._validate_button: ui.Button | None = None
        self._export_button: ui.Button | None = None
        self._report_picker: FilePickerDialog | None = None
        self._label_subscriptions.append(self._status_model.subscribe_value_changed_fn(self._on_status_message))
        self._build_ui()
        self._ui_ready = True
        self._unsubscribe = self._controller.subscribe(self._on_controller_changed)
        if self._profile_selector.selection is not None:
            self._on_profile_selected(self._profile_selector.selection)
        self._use_current_stage()
        self._fit_to_application()
        self._placement_task = asyncio.ensure_future(self._place_after_layout())
        # Users can dock the window through the Kit workspace.

    def _fit_to_application(self) -> None:
        """Keep the initial floating window and its title bar inside the application."""
        if self.docked:
            return
        settings = carb.settings.get_settings()
        width = ui.Workspace.get_main_window_width() or settings.get_as_int("/app/window/width") or 1280
        height = ui.Workspace.get_main_window_height() or settings.get_as_int("/app/window/height") or 720
        self.width = min(1100, max(1, width - 48))
        self.height = min(800, max(1, height - 72))
        self.setPosition(max(0, (width - self.width) / 2), max(0, (height - self.height - 24) / 2))

    async def _place_after_layout(self) -> None:
        """Fit once after native workspace restoration, then leave user geometry unchanged."""
        await omni.kit.app.get_app().next_update_async()
        if self._ui_ready:
            self._fit_to_application()
        self._placement_task = None

    @property
    def is_validating(self) -> bool:
        """Return whether a validation job already owns this results window."""
        return self._controller.running

    def reserve_saved_validation(self, asset_uri: str, profile_id: str, version: str) -> None:
        """Reserve the results window synchronously before an isolated job starts."""
        if self.is_validating:
            raise RuntimeError("SimReady validation is already running. Wait for it to finish or cancel it.")
        resolved = self._resolver.resolve(profile_id, version)
        self._profile_selector.select(profile_id, version, notify=False)
        self._controller.set_profile(resolved)
        self._optional_frame.rebuild()
        self._use_stage_model.set_value(False)
        self._source_model.set_value(asset_uri)
        self._controller.set_asset(asset_uri)
        self._controller.running = True
        self._controller.progress = 0
        self._controller.results = ()
        self._saved_report = None
        self._on_controller_changed()

    def attach_saved_validation_task(self, task: asyncio.Task) -> None:
        """Connect the existing Cancel action to a reserved isolated job."""
        self._controller._task = task

    def complete_saved_validation(self, report: dict[str, Any], error: str = "") -> None:
        """Show read-only worker findings while retaining the original report for export."""
        if not self._ui_ready:
            return
        results = []
        for entry in report.get("requirements", ()):
            issues = tuple(
                ReportIssue(
                    message=finding.get("message", ""),
                    severity=IssueSeverity[finding.get("severity", "Error").upper()],
                    at=finding.get("location", ""),
                    code=finding.get("code", ""),
                    reported_suggestion=finding.get("suggestion", ""),
                    reported_rule=finding.get("rule", ""),
                )
                for finding in entry.get("findings", ())
            )
            results.append(
                RequirementResult(
                    feature_id=entry["feature_id"],
                    feature_name=entry["feature_name"],
                    optional_feature=entry["optional_feature"],
                    code=entry["code"],
                    name=entry["name"],
                    guidance=entry["guidance"],
                    documentation_path=entry["documentation_path"],
                    category=entry["category"],
                    rule_name=entry["rule"],
                    status=RequirementStatus(entry["status"]),
                    issues=issues,
                )
            )
        self._controller.results = tuple(results)
        self._saved_report = report
        self._saved_report_results = self._controller.results
        self._controller.error_message = error
        self._controller.progress = 1 if not error else 0
        self._controller.running = False
        self._controller._task = None
        self._on_controller_changed()

    def destroy(self) -> None:
        """Release controller, picker, dialogs, and UI resources."""
        self._ui_ready = False
        if self._placement_task is not None:
            self._placement_task.cancel()
            self._placement_task = None
        self._expand_subscription = None
        if self._unsubscribe is not None:
            self._unsubscribe()
            self._unsubscribe = None
        self._controller.cleanup()
        self._close_picker("_file_picker")
        self._close_picker("_report_picker")
        self._profile_selector.destroy()
        if self._confirm_dialog is not None:
            self._confirm_dialog.hide()
            self._confirm_dialog = None
        self._optional_subscriptions.clear()
        self._label_subscriptions.clear()
        super().destroy()

    def _build_ui(self) -> None:
        self.frame.style = STYLE
        with self.frame:
            with ui.ZStack():
                ui.Rectangle(style={"background_color": BACKGROUND})
                with ui.VStack(spacing=0):
                    with ui.HStack():
                        ui.Spacer(width=8)
                        with ui.VStack(spacing=0):
                            ui.Spacer(height=8)
                            self._configuration_card = ui.ZStack(height=0)
                            with self._configuration_card:
                                ui.Rectangle(style={"background_color": PANEL, "border_radius": 6})
                                with ui.HStack():
                                    ui.Spacer(width=24)
                                    with ui.VStack(spacing=0, height=0):
                                        ui.Spacer(height=24)
                                        ui.Label("SimReady Asset Validation", height=32, name="window_title")
                                        ui.Spacer(height=14.5)
                                        self._build_source_panel()
                                        ui.Spacer(height=24)
                                    ui.Spacer(width=24)
                            ui.Spacer(height=8)
                            with ui.HStack(spacing=8):
                                with ui.VStack(spacing=8, width=ui.Fraction(0.65)):
                                    self._build_command_bar()
                                    self._build_summary_bar()
                                    with ui.ScrollingFrame(
                                        name="results",
                                        horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                                    ):
                                        self._results_tree = ui.TreeView(
                                            self._results_model,
                                            delegate=self._results_delegate,
                                            root_visible=False,
                                            header_visible=True,
                                            columns_resizable=True,
                                            column_widths=[ui.Fraction(0.42), ui.Pixel(130), ui.Fraction(0.44)],
                                            identifier="simready_validation_results",
                                        )
                                        self._results_tree.set_selection_changed_fn(self._on_selection_changed)
                                        self._results_delegate.toggle_fn = self._results_tree.set_expanded
                                with ui.ZStack(width=ui.Fraction(0.35)):
                                    ui.Rectangle(style={"background_color": DETAILS, "border_radius": 6})
                                    with ui.HStack():
                                        ui.Spacer(width=24)
                                        with ui.VStack(spacing=24):
                                            ui.Spacer(height=0)
                                            ui.Label("Selected Result", height=24, name="details_heading")
                                            self._details_frame = ui.Frame()
                                            self._details_frame.set_build_fn(self._build_details)
                                            self._details_frame.set_computed_content_size_changed_fn(
                                                self._on_details_resized
                                            )
                                            ui.Spacer(height=0)
                                        ui.Spacer(width=24)
                            ui.Spacer(height=8)
                        ui.Spacer(width=8)

    def _checkbox(self, model: ui.SimpleBoolModel, identifier: str = "") -> ui.CheckBox:
        """Use Render Settings' native checkbox sizing, theme, and vertical centering."""
        with ui.VStack(width=10, style={"margin_width": 0}):
            ui.Spacer()
            checkbox = ui.CheckBox(model=model, width=10, height=0, name="greenCheck", identifier=identifier)
            ui.Spacer()
        return checkbox

    def _build_source_panel(self) -> None:
        with ui.VStack(spacing=14.5, height=0):
            with ui.HStack(height=26, spacing=12):
                ui.Label("Asset", width=70, name="muted", style={"font_size": 14})
                with ui.HStack(width=0, spacing=10):
                    self._stage_checkbox = self._checkbox(self._use_stage_model, "simready_use_stage")
                    ui.Label("Use Current Stage", width=0)
                self._source_field = ui.StringField(
                    self._source_model, height=26, style={"padding": 4}, identifier="simready_asset_path"
                )
                self._source_model.add_end_edit_fn(self._on_source_edited)
                self._browse_button = ui.Button(
                    width=26,
                    height=26,
                    image_width=16,
                    image_height=16,
                    clicked_fn=self._open_file_picker,
                    tooltip="Browse USD asset",
                    identifier="simready_browse",
                    style=get_folder_picker_icon_button_style(),
                )
                self._use_stage_model.add_value_changed_fn(self._on_source_mode_changed)
            self._build_profile_panel()

    def _build_profile_panel(self) -> None:
        with ui.VStack(spacing=12, height=0):
            with ui.HStack(height=0, spacing=12):
                ui.Label("Profile", width=70, height=22, name="muted", style={"font_size": 14})
                self._profile_selector = ProfileSelector(self._on_profile_selected, self._profile_catalog)
                self._bind_label(
                    self._feature_summary_model, height=22, name="muted", alignment=ui.Alignment.RIGHT_CENTER
                )
            self._optional_frame = ui.Frame(height=0)
            self._optional_frame.set_build_fn(self._build_optional_features)

    def _close_profile_picker(self) -> None:
        self._profile_selector.close()

    def _on_profile_selected(self, selection: ProfileSelection) -> None:
        self._resolve_profile(selection.profile_id, selection.version)

    def _build_command_bar(self) -> None:
        self._command_bar = ui.HStack(height=34, spacing=16)
        with self._command_bar:
            self._validate_button = ui.Button(
                "Validate Asset",
                height=34,
                name="validate",
                style={"margin": 0},
                clicked_fn=self._on_validate,
                identifier="simready_validate",
            )
            self._export_button = ui.Button(
                "Export Report...",
                width=186,
                height=34,
                name="export_disabled",
                style={"margin": 0},
                clicked_fn=self._open_report_picker,
                enabled=False,
                identifier="simready_export_report",
            )

    def _build_summary_bar(self) -> None:
        self._summary_bar = ui.ZStack(height=34)
        with self._summary_bar:
            self._summary_background = ui.Rectangle(style={"background_color": GROUP, "border_radius": 4})
            self._idle_panel = ui.ZStack()
            with self._idle_panel:
                with ui.HStack():
                    ui.Spacer(width=16)
                    self._bind_label(self._status_model, name="muted", elided_text=True)
                    ui.Spacer(width=16)
            self._progress_row = ui.HStack(visible=False)
            with self._progress_row:
                ui.Spacer(width=4)
                with ui.VStack():
                    ui.Spacer()
                    self._progress_bar = ui.ZStack(height=22)
                    with self._progress_bar:
                        ui.Rectangle(style={"background_color": 0xFF232220, "border_radius": 3})
                        with ui.HStack():
                            self._progress_fill = ui.ZStack(width=ui.Percent(0))
                            with self._progress_fill:
                                ui.Rectangle(style={"background_color": 0xFFF98A00, "border_radius": 3})
                            ui.Spacer()
                        self._progress_label = self._bind_label(
                            self._status_model,
                            alignment=ui.Alignment.CENTER,
                            elided_text=True,
                            style={"color": 0xFFFFFFFF, "font_size": 18},
                        )
                        self._zero_progress_label = self._bind_label(
                            self._status_model,
                            alignment=ui.Alignment.CENTER,
                            visible=False,
                            style={"color": 0xFFFFFFFF, "font_size": 18},
                        )
                        with ui.HStack(height=22):
                            ui.Spacer()
                            self._cancel_button = ui.Button(
                                image_url="${glyphs}/times_circle.svg",
                                image_width=22,
                                image_height=22,
                                width=22,
                                height=22,
                                clicked_fn=self._controller.cancel,
                                tooltip="Cancel validation",
                                identifier="simready_cancel",
                                style={
                                    "background_color": 0,
                                    "padding": 0,
                                    "margin": 0,
                                    "Button.Image": {"color": MUTED},
                                },
                            )
                    ui.Spacer()
                ui.Spacer(width=4)
            self._counts_panel = ui.ZStack(visible=False)
            with self._counts_panel:
                self._build_status_counts()

        self._build_result_filters()

    def _build_status_counts(self) -> None:
        # Natural-width groups and flexible gaps keep this panel inside the same
        # column as the action row, even when the window is docked narrowly.
        with ui.HStack(spacing=0):
            ui.Spacer(width=16)
            for index, status in enumerate(RequirementStatus):
                if index:
                    ui.Spacer()
                with ui.HStack(width=0, spacing=8):
                    status_icon(status.value)
                    self._bind_label(
                        self._count_models[status],
                        width=0,
                        name="muted" if status is RequirementStatus.NOT_IMPLEMENTED else "",
                    )
            ui.Spacer(width=16)

    def _build_result_filters(self) -> None:
        with ui.HStack(height=34, spacing=16):
            ui.Label("Filter", width=30, name="muted", style={"font_size": 14})
            with ui.VStack():
                ui.Spacer()
                ui.StringField(self._search_model, height=24, style={"padding": 4}, identifier="simready_result_filter")
                ui.Spacer()
            self._search_model.add_value_changed_fn(lambda _: self._apply_filters())
            with ui.HStack(width=98, spacing=8):
                self._checkbox(self._failures_model, "simready_failures_only")
                ui.Label("Failures only", name="muted", style={"font_size": 14})
            with ui.HStack(width=112, spacing=8):
                self._checkbox(self._actionable_model, "simready_actionable_only")
                ui.Label("Actionable only", name="muted", style={"font_size": 14})
            self._failures_model.add_value_changed_fn(lambda _: self._apply_filters())
            self._actionable_model.add_value_changed_fn(lambda _: self._apply_filters())

    def _bind_label(self, model: ui.SimpleStringModel, **kwargs: Any) -> ui.Label:
        label = ui.Label(model.as_string, **kwargs)

        def _on_changed(changed_model: ui.SimpleStringModel) -> None:
            label.text = changed_model.as_string

        self._label_subscriptions.append(model.subscribe_value_changed_fn(_on_changed))
        return label

    def _build_optional_features(self) -> None:
        self._optional_models.clear()
        self._optional_subscriptions.clear()
        profile = self._controller.profile
        if profile is None:
            return
        optional_features = [feature for feature in profile.features if feature.optional]
        if not optional_features:
            return
        # Selector-based profiles can expose dozens of optional contracts; scroll past a few rows so
        # the list cannot push the results and details panels out of the window.
        visible_rows = min(len(optional_features), _OPTIONAL_VISIBLE_ROWS)
        scroll_frame = ui.ScrollingFrame(
            height=visible_rows * (_OPTIONAL_ROW_HEIGHT + _OPTIONAL_ROW_SPACING) - _OPTIONAL_ROW_SPACING,
            horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
            vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
        )
        with scroll_frame, ui.VStack(spacing=_OPTIONAL_ROW_SPACING, height=0):
            for feature in optional_features:
                with ui.HStack(height=_OPTIONAL_ROW_HEIGHT):
                    model = ui.SimpleBoolModel(False)
                    self._optional_models[feature.definition.feature_id] = model
                    self._checkbox(model)
                    ui.Label(
                        f"{feature.definition.display_name} ({len(feature.requirements)} implemented rules)",
                        tooltip=feature.definition.feature_id,
                    )
                    subscription = model.add_value_changed_fn(
                        lambda changed, feature_id=feature.definition.feature_id: self._controller.set_optional_feature_enabled(
                            feature_id, changed.as_bool
                        )
                    )
                    self._optional_subscriptions.append(subscription)

    def _on_details_resized(self) -> None:
        """Reflow wrapped detail text when the available sidebar width changes."""
        width = int(self._details_frame.computed_width)
        if width > 0 and width != self._details_width:
            self._details_width = width
            self._details_frame.rebuild()

    def _build_details(self) -> None:
        result = self._selected_result
        with ui.VStack(spacing=24, width=ui.Fraction(1)):
            if result is None:
                ui.Spacer()
                return
            with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
                self._build_details_body(result)
            self._build_details_actions()

    def _build_details_body(self, result: RequirementResult) -> None:
        issue = self._selected_issue
        with ui.VStack(spacing=24, height=0, width=max(1, self._details_width - 8)):
            with ui.VStack(spacing=12, height=0, width=ui.Fraction(1)):
                ui.Label(
                    f"{result.code}: {result.name}",
                    word_wrap=True,
                    height=0,
                    alignment=ui.Alignment.LEFT_TOP,
                    width=ui.Fraction(1),
                    name="selected_item",
                    identifier="simready_selected_item",
                )
                with ui.HStack(height=20, spacing=8):
                    status_icon(result.status.value)
                    ui.Label(f"Status: {result.status.value}", style={"color": STATUS_COLORS[result.status.value]})
                    ui.Label(
                        "Auto fix available" if self._can_apply_fix() else "No auto fix",
                        name="muted",
                        alignment=ui.Alignment.RIGHT_CENTER,
                    )
            ui.Separator(height=1)
            self._build_location_banner(issue)
            with ui.VStack(spacing=8, height=0):
                for label, value in (
                    ("Feature", result.feature_name + (" (optional)" if result.optional_feature else "")),
                    ("Category", result.category or "None"),
                    ("Validator", result.rule_name or "Not registered"),
                    ("Findings", str(len(result.issues))),
                ):
                    with ui.HStack(spacing=12, height=0):
                        ui.Label(label, width=76, name="muted")
                        ui.Label(value, word_wrap=True, height=0, alignment=ui.Alignment.LEFT_TOP, width=ui.Fraction(1))
            ui.Separator(height=1)
            self._guidance_label = ui.Label(
                result.guidance or "No requirement guidance is available.",
                word_wrap=True,
                height=0,
                alignment=ui.Alignment.LEFT_TOP,
                width=ui.Fraction(1),
                identifier="simready_selected_guidance",
            )
            if issue is not None:
                ui.Label(issue.message, word_wrap=True, height=0, alignment=ui.Alignment.LEFT_TOP, width=ui.Fraction(1))
                if isinstance(issue, ReportIssue) and issue.reported_suggestion:
                    ui.Label(
                        f"Suggested action: {issue.reported_suggestion}", word_wrap=True, height=0, width=ui.Fraction(1)
                    )
                if issue.suggestions:
                    ui.Label(
                        f"Suggested action: {issue.suggestion.message}",
                        word_wrap=True,
                        height=0,
                        alignment=ui.Alignment.LEFT_TOP,
                        width=ui.Fraction(1),
                    )

    def _build_location_banner(self, issue: Issue | ReportIssue | None) -> None:
        location = location_text(issue.at) if issue is not None else ""
        with ui.VStack(spacing=8, height=0):
            ui.Label("Location", name="muted")
            ui.Label(
                location or "Whole asset (no specific prim reported)",
                elided_text=True,
                width=ui.Fraction(1),
                tooltip=location,
            )

    def _build_details_actions(self) -> None:
        with ui.VStack(spacing=10, height=78):
            with ui.HStack(height=34, spacing=10):
                ui.Button("Open requirement docs", width=ui.Fraction(0.59), clicked_fn=self._open_requirement_docs)
                ui.Button("Copy details", width=ui.Fraction(0.41), clicked_fn=self._copy_details)
            with ui.HStack(height=34, spacing=10):
                ui.Button(
                    "Select affected prim",
                    width=ui.Fraction(0.59),
                    clicked_fn=self._select_affected_prim,
                    enabled=self._can_select_affected_prim(),
                    identifier="simready_select_prim",
                )
                can_fix = self._can_apply_fix()
                ui.Button(
                    "Apply Fix",
                    width=ui.Fraction(0.41),
                    clicked_fn=self._confirm_fix,
                    name="apply_fix" if can_fix else "apply_fix_disabled",
                    enabled=can_fix,
                    identifier="simready_apply_fix",
                )

    def _on_status_message(self, model: ui.SimpleStringModel) -> None:
        """Keep operation feedback visible when completed counts occupy the status bar."""
        message = model.as_string
        if message and message not in ("No Validation", "Validation Complete") and not message.endswith("%"):
            notification_manager.post_notification(message, duration=5)

    def _on_source_mode_changed(self, model: ui.SimpleBoolModel) -> None:
        if model.as_bool:
            self._use_current_stage()
        else:
            self._use_path()

    def _on_source_edited(self, *args: Any) -> None:
        if self._use_stage_model.as_bool:
            self._use_stage_model.set_value(False)
        else:
            self._use_path()

    def _resolve_profile(self, profile_id: str, version: str) -> None:
        try:
            self._controller.set_profile(self._resolver.resolve(profile_id, version))
            self._optional_frame.rebuild()
        except ProfileResolutionError as exc:
            self._status_model.set_value(str(exc))

    def _use_current_stage(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            self._controller.set_asset(None)
            self._source_model.set_value("")
            return
        self._use_stage_model.set_value(True)
        self._controller.set_asset(stage)
        identifier = stage.GetRootLayer().identifier
        self._source_model.set_value(identifier)

    def _use_path(self) -> None:
        path = self._source_model.get_value_as_string().strip()
        self._controller.set_asset(path or None)

    def _open_file_picker(self) -> None:
        self._close_picker("_file_picker")
        self._file_picker = FilePickerDialog(
            "Select USD Asset",
            allow_multi_selection=False,
            apply_button_label="Select",
            click_apply_handler=self._on_file_selected,
            enable_file_bar=False,
            file_extension_options=[
                (".usd", "USD File"),
                (".usda", "USD Ascii File"),
                (".usdc", "USD Binary File"),
                (".usdz", "USD Package"),
            ],
        )
        self._file_picker.show()

    def _on_file_selected(self, file_name: str, dir_name: str) -> None:
        path = str(Path(dir_name).joinpath(file_name))
        self._source_model.set_value(path)
        self._use_stage_model.set_value(False)
        self._controller.set_asset(path)
        self._close_picker("_file_picker")

    def _close_picker(self, owner_attribute: str) -> None:
        """Clear an owned file picker before hiding and retiring it after the callback frame.

        Args:
            owner_attribute: Name of the owned ``_file_picker`` or ``_report_picker`` attribute.
        """
        picker = getattr(self, owner_attribute)
        if picker is None:
            return
        setattr(self, owner_attribute, None)
        picker.hide()

        async def destroy_picker() -> None:
            await omni.kit.app.get_app().next_update_async()
            picker.destroy()

        asyncio.ensure_future(destroy_picker())

    def _open_report_picker(self) -> None:
        if not self._controller.results:
            self._status_model.set_value("Run validation before exporting a report.")
            return
        self._close_picker("_report_picker")
        self._report_picker = FilePickerDialog(
            "Export Validation Report",
            allow_multi_selection=False,
            apply_button_label="Save",
            click_apply_handler=self._on_report_path_selected,
            current_filename=self._default_report_name(),
            file_extension_options=[(".json", "JSON Report")],
        )
        self._report_picker.show()

    def _on_report_path_selected(self, file_name: str, dir_name: str) -> None:
        self._close_picker("_report_picker")
        if not file_name:
            self._status_model.set_value("Enter a report file name.")
            return
        try:
            destination = write_report(Path(dir_name) / file_name, self._build_report())
        except OSError as exc:
            self._status_model.set_value(f"Report export failed: {exc}")
            return
        self._status_model.set_value(f"Report exported to {destination}")

    def _build_report(self) -> dict[str, Any]:
        if self._saved_report is not None and self._saved_report_results is self._controller.results:
            return self._saved_report
        asset = self._controller.asset
        asset_label = (
            asset.GetRootLayer().identifier
            if isinstance(asset, Usd.Stage)
            else str(asset or self._source_model.get_value_as_string())
        )
        return build_report(
            self._controller.results,
            self._controller.profile,
            asset_label,
            [feature.definition.feature_id for feature in self._controller.selected_features],
        )

    def _default_report_name(self) -> str:
        profile = self._controller.profile
        stem = profile.definition.profile_id if profile is not None else "simready"
        return f"{stem}_validation_report.json"

    def _on_validate(self) -> None:
        if self._controller.running:
            return
        self._saved_report = None
        try:
            if self._use_stage_model.as_bool:
                self._use_current_stage()
            else:
                self._use_path()
            self._controller.start_validation()
            self._validate_button.enabled = False
        except RuntimeError as exc:
            self._status_model.set_value(str(exc))

    def _on_controller_changed(self) -> None:
        if not self._ui_ready:
            return
        self._configuration_card.enabled = not self._controller.running
        if self._controller.running:
            self._close_profile_picker()
        has_run = self._controller.running or bool(self._controller.results) or bool(self._controller.error_message)
        progress = self._controller.progress if has_run else 0.0
        self._progress_model.set_value(progress)
        self._progress_fill.width = ui.Percent(100 * progress)
        completed = (
            not self._controller.running and bool(self._controller.results) and not self._controller.error_message
        )
        self._progress_row.visible = self._controller.running
        self._counts_panel.visible = completed
        self._idle_panel.visible = not self._controller.running and not completed
        self._progress_label.visible = progress > 0.0
        self._zero_progress_label.visible = progress <= 0.0
        if self._validate_button is not None:
            profile = self._controller.profile
            profile_id = profile.definition.profile_id if profile is not None else ""
            if profile_id.startswith("Robot-"):
                asset_kind = "Robot"
            elif profile_id.startswith(("Prop-", "Robotics-Prop")):
                asset_kind = "Props"
            else:
                asset_kind = "Asset"
            self._validate_button.text = f"Validate {asset_kind}"
            self._validate_button.enabled = self._controller.can_validate
        if self._export_button is not None:
            self._export_button.name = "export" if completed else "export_disabled"
            self._export_button.enabled = completed
        # Leave the list alone for percentage-only updates, and retain the selected
        # finding when a fresh snapshot still contains it.
        if self._displayed_results != self._controller.results:
            self._displayed_results = self._controller.results
            if self._selected_result is not None:
                previous = self._selected_result
                self._selected_result = next(
                    (
                        result
                        for result in self._controller.results
                        if (result.feature_id, result.code) == (previous.feature_id, previous.code)
                    ),
                    None,
                )
                issues = self._selected_result.issues if self._selected_result is not None else ()
                self._selected_issue = next(
                    (issue for issue in issues if issue == self._selected_issue), issues[0] if issues else None
                )
            self._results_delegate.reset()
            self._results_model.update(self._controller.results)
            self._expand_features()
        if self._selected_result is not None or self._selected_issue is None:
            self._details_frame.rebuild()
        self._update_summary()
        if self._controller.error_message:
            self._status_model.set_value(self._controller.error_message)
        elif self._controller.running:
            self._status_model.set_value(f"{self._controller.progress:.0%}")
        elif completed:
            self._status_model.set_value("Validation Complete")
        else:
            self._status_model.set_value("No Validation")

    def _update_summary(self) -> None:
        profile = self._controller.profile
        optional_count = sum(feature.optional for feature in profile.features) if profile is not None else 0
        self._optional_frame.visible = bool(optional_count)
        self._feature_summary_model.set_value(
            f"{len(profile.features) - optional_count} required feature(s), {optional_count} optional feature(s)"
            if profile is not None
            else ""
        )
        counts = dict.fromkeys(RequirementStatus, 0)
        for result in self._controller.results:
            counts[result.status] += 1
        for status, model in self._count_models.items():
            model.set_value(f"{status.value}: {counts[status]}")

    def _apply_filters(self) -> None:
        self._results_delegate.reset()
        self._results_model.set_filters(
            self._search_model.get_value_as_string(),
            self._failures_model.as_bool,
            self._actionable_model.as_bool,
        )
        self._expand_features()

    def _expand_features(self) -> None:
        for feature_item in self._results_model.roots:
            self._results_tree.set_expanded(feature_item, True, False)
        self._expand_subscription = None
        remaining = 2

        def expand_after_rebuild(event: Any) -> None:
            nonlocal remaining
            remaining -= 1
            if remaining == 0 and self._ui_ready:
                for feature_item in self._results_model.roots:
                    self._results_tree.set_expanded(feature_item, True, False)
                self._expand_subscription = None

        self._expand_subscription = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=expand_after_rebuild,
            observer_name="SimReady expand feature groups",
        )

    def _on_selection_changed(self, items: list[Any]) -> None:
        self._results_delegate.set_selection(items)
        self._selected_result = None
        self._selected_issue = None
        if items:
            item = items[0]
            if isinstance(item, RequirementItem):
                self._selected_result = item.result
                self._selected_issue = item.result.issues[0] if item.result.issues else None
            elif isinstance(item, FindingItem) and isinstance(item.parent, RequirementItem):
                self._selected_result = item.parent.result
                self._selected_issue = item.issue
        self._details_frame.rebuild()

    def _open_requirement_docs(self) -> None:
        if self._selected_result is None:
            return
        base = carb.settings.get_settings().get(_DOCS_URL_SETTING)
        webbrowser.open(_requirement_docs_url(self._selected_result.documentation_path, base))

    def _copy_details(self) -> None:
        if self._selected_result is None:
            return
        result = self._selected_result
        issue_text = "\n".join(
            f"- {issue.severity.name}: {issue.message} ({location_text(issue.at) or 'Asset'})"
            for issue in result.issues
        )
        text = (
            f"{result.code} {result.name}\n"
            f"Status: {result.status.value}\n"
            f"Rule: {result.category}/{result.rule_name}\n"
            f"Guidance: {result.guidance}\n{issue_text}"
        )
        omni.kit.clipboard.copy(text)

    def _affected_prim_path(self) -> Sdf.Path | None:
        issue = self._selected_issue
        if issue is None or not isinstance(self._controller.asset, Usd.Stage):
            return None
        at = issue.at
        candidates = at if isinstance(at, (list, tuple)) else [at]
        for candidate in candidates:
            path = getattr(candidate, "path", None)
            if isinstance(path, Sdf.Path):
                return path.GetPrimPath() if path.IsPropertyPath() else path
        return None

    def _can_select_affected_prim(self) -> bool:
        return self._affected_prim_path() is not None

    def _select_affected_prim(self) -> None:
        prim_path = self._affected_prim_path()
        if prim_path is None:
            return
        omni.usd.get_context().get_selection().set_selected_prim_paths([str(prim_path)], True)

    def _can_apply_fix(self) -> bool:
        issue = self._selected_issue
        return (
            not self._controller.running
            and isinstance(self._controller.asset, Usd.Stage)
            and isinstance(issue, Issue)
            and bool(issue.suggestions)
            and bool(issue.all_fix_sites)
        )

    def _confirm_fix(self) -> None:
        if not self._can_apply_fix() or self._selected_issue is None:
            return
        issue = self._selected_issue

        def apply(dialog: Any) -> None:
            dialog.hide()
            self._confirm_dialog = None
            asyncio.ensure_future(self._apply_fix(issue))

        def cancel(dialog: Any) -> None:
            dialog.hide()
            self._confirm_dialog = None

        self._confirm_dialog = omni.kit.window.popup_dialog.MessageDialog(
            title="Apply validator fix",
            message=(
                f"{issue.suggestion.message}\n\n"
                "The fix will modify the current stage and re-run validation. The stage will not be saved automatically."
            ),
            ok_label="Apply",
            cancel_label="Cancel",
            ok_handler=apply,
            cancel_handler=cancel,
        )
        self._confirm_dialog.show()

    async def _apply_fix(self, issue: Issue) -> None:
        try:
            result = await self._controller.apply_fix_async(issue)
            self._status_model.set_value(
                "Fix applied." if result.status is FixStatus.SUCCESS else f"Fix failed: {result.status.name}"
            )
        except RuntimeError as exc:
            self._status_model.set_value(str(exc))
