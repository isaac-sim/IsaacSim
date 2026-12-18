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

"""Optional SimReady controls shared with the validator's public integration API."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from typing import Any

import omni.kit.app
import omni.ui as ui
from omni.kit.window.filepicker import FilePickerDialog


def _load_validation_api() -> Any | None:
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("isaacsim.asset.validation.ui"):
        return None
    try:
        import isaacsim.asset.validation.ui as api

        return (
            api
            if all(
                hasattr(api, name)
                for name in ("ProfileCatalog", "ProfileSelector", "start_saved_asset_validation", "default_report_uri")
            )
            else None
        )
    except (ImportError, RuntimeError):
        return None


@dataclass(frozen=True)
class SavedValidationRequest:
    """Committed optional validation configuration for one successful Save."""

    profile_id: str
    version: str
    report_uri: str


class SaveValidationSection:
    """Own opt-in validation controls without requiring the validator extension."""

    def __init__(self) -> None:
        self.enabled_model = ui.SimpleBoolModel(False)
        self.report_model = ui.SimpleStringModel("")
        self._selection = None
        self._selector = None
        self._controls = None
        self._report_picker = None
        self.browsing_report = False
        self._host = None
        self._asset_uri = ""
        self._report_edited = False
        self._setting_report = False
        self._enabled_subscription = self.enabled_model.subscribe_value_changed_fn(self._on_enabled)
        self._report_subscription = self.report_model.subscribe_value_changed_fn(self._on_report_changed)
        self.report_model.add_end_edit_fn(self._on_report_end_edit)

    def reset(self, asset_uri: str) -> None:
        """Default every new Save review to validation disabled and an asset-local report."""
        self.close()
        self.enabled_model.set_value(False)
        self._selection = None
        self._asset_uri = asset_uri
        self._reset_report_default(_load_validation_api())

    def _reset_report_default(self, api: Any | None) -> None:
        """Refresh the displayed default through the available validator's naming policy.

        Args:
            api: Available validator UI integration, or ``None`` to clear the displayed default.
        """
        uri = (
            api.default_report_uri(self._asset_uri)
            if api is not None and self._asset_uri and not self._asset_uri.startswith("anon:")
            else ""
        )
        self._setting_report = True
        self.report_model.set_value(uri)
        self._setting_report = False
        self._report_edited = False

    def _on_report_changed(self, model: ui.SimpleStringModel) -> None:
        if not self._setting_report:
            self._report_edited = True

    def _on_report_end_edit(self, model: ui.SimpleStringModel) -> None:
        if not model.as_string.strip():
            self._reset_report_default(_load_validation_api())

    def _close_report_picker(self) -> None:
        if self._report_picker is None:
            return
        picker = self._report_picker
        self._report_picker = None
        self.browsing_report = False
        picker.set_visibility_changed_listener(None)
        picker.hide()
        if self._host is not None:
            self._host.visible = True
            self._host.focus()

        async def retire() -> None:
            await omni.kit.app.get_app().next_update_async()
            picker.destroy()

        asyncio.ensure_future(retire())

    def _on_enabled(self, model: ui.SimpleBoolModel) -> None:
        if self._controls is not None:
            self._controls.enabled = model.as_bool
        if not model.as_bool and self._selector is not None:
            self._selector.close()

    def _on_selected(self, selection: Any) -> None:
        self._selection = selection

    def build(self, host: ui.Window | None = None) -> None:
        """Render a compact optional block using the existing profile selector and browse style."""
        self.close()
        self._host = host
        api = _load_validation_api()
        catalog = api.ProfileCatalog() if api is not None else None
        available = catalog is not None and bool(catalog.ids)
        if available and not self._report_edited:
            self._reset_report_default(api)
        if not available:
            self.enabled_model.set_value(False)
        with ui.CollapsableFrame("SimReady Validation", collapsed=False, height=0):
            with ui.VStack(spacing=4, height=0):
                with ui.HStack(height=22, spacing=8):
                    ui.CheckBox(self.enabled_model, width=16, enabled=available, identifier="save_validate_asset")
                    ui.Label("Validate saved asset", width=160)
                    if not available:
                        hint = (
                            "No validation profiles available."
                            if api is not None
                            else "Enable SimReady Asset Validation to use this option."
                        )
                        ui.Label(hint, style={"color": 0xFFA1A1AA})
                if not available:
                    return
                self._controls = ui.VStack(height=0, spacing=4, enabled=self.enabled_model.as_bool)
                with self._controls:
                    with ui.HStack(height=22, spacing=12):
                        ui.Label("Profile", width=70)
                        self._selector = api.ProfileSelector(self._on_selected, catalog=catalog, popup=True)
                        if self._selection is not None:
                            self._selector.select(self._selection.profile_id, self._selection.version, notify=False)
                        else:
                            self._selection = self._selector.selection
                    with ui.HStack(height=26, spacing=12):
                        ui.Label("Report", width=70)
                        ui.StringField(
                            self.report_model,
                            height=26,
                            identifier="save_validation_report",
                            tooltip=(
                                "Defaults beside the asset as <asset filename>.simready-validation.json; "
                                "existing reports are replaced."
                            ),
                            style={"padding": 4},
                        )
                        from isaacsim.gui.components.style import get_folder_picker_icon_button_style

                        ui.Button(
                            width=26,
                            height=26,
                            image_width=16,
                            image_height=16,
                            clicked_fn=self._browse_report,
                            tooltip="Choose validation report location",
                            identifier="save_validation_report_browse",
                            style=get_folder_picker_icon_button_style(),
                        )

    def snapshot(self) -> SavedValidationRequest | None:
        """Freeze explicit profile/version and report location before closing the review."""
        if not self.enabled_model.as_bool or self._selection is None:
            return None
        self._on_report_end_edit(self.report_model)
        return SavedValidationRequest(
            self._selection.profile_id,
            self._selection.version,
            self.report_model.as_string.strip() if self._report_edited else "",
        )

    def _browse_report(self) -> None:
        self._close_report_picker()
        value = self.report_model.as_string.replace("\\", "/")
        directory, filename = value.rsplit("/", 1) if "/" in value else ("", value)
        self.browsing_report = True
        if self._host is not None:
            # Kit's nonmodal file picker cannot receive input behind Review Save's modal pane.
            self._host.visible = False
        try:
            self._report_picker = FilePickerDialog(
                "Save SimReady Validation Report",
                allow_multi_selection=False,
                apply_button_label="Save",
                click_apply_handler=self._on_report_selected,
                click_cancel_handler=lambda *_args: self._close_report_picker(),
                file_extension_options=[(".json", "JSON Report")],
                current_directory=directory + "/" if directory else None,
                current_filename=filename,
            )
        except Exception:
            self.browsing_report = False
            if self._host is not None:
                self._host.visible = True
                self._host.focus()
            raise
        picker = self._report_picker
        picker.hide()
        picker.set_visibility_changed_listener(self._on_report_picker_visibility)

        async def show_after_frame() -> None:
            await omni.kit.app.get_app().next_update_async()
            if picker is not self._report_picker:
                return
            picker.show()

        asyncio.ensure_future(show_after_frame())

    def _on_report_picker_visibility(self, visible: bool) -> None:
        if not visible and self._report_picker is not None:
            self._close_report_picker()

    def _on_report_selected(self, file_name: str, dir_name: str) -> None:
        if file_name:
            self.report_model.set_value(dir_name.rstrip("/\\") + "/" + file_name)
        self._close_report_picker()

    def close(self) -> None:
        """Release transient UI objects while retaining the committed review configuration."""
        if self._selector is not None:
            self._selector.destroy()
            self._selector = None
        self._controls = None
        self._host = None
        self._close_report_picker()
        self.browsing_report = False

    def destroy(self) -> None:
        """Release subscriptions and any open selector or report picker."""
        self.close()
        self._enabled_subscription = None
        self._report_subscription = None
