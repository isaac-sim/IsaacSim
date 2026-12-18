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

"""Preferences page for choosing how Isaac Sim File Save handles asset edits."""

import omni.kit.app
import omni.ui as ui
from omni.kit.window.preferences import SettingType
from omni.kit.window.preferences.scripts.pages.stage_page import StagePreferences

from .save_settings import DEFAULT_SAVE_PROFILE_SETTING, DIRECT_LAYER_SAVE, PROFILE_DRIVEN_SAVE, SAVE_BEHAVIOR_SETTING

__all__ = ["AssetTransformerSavePreferences"]


class AssetTransformerSavePreferences(StagePreferences):
    """Extend Kit's Stage Save options while retaining its existing controls."""

    def __init__(self) -> None:
        super().__init__()
        self._profile_row = None
        self._save_behavior_subscription = omni.kit.app.SettingChangeSubscription(
            SAVE_BEHAVIOR_SETTING, self._on_save_behavior_changed
        )

    def create_setting_widget(
        self, label_name: str, setting_path: str, setting_type: SettingType, **kwargs: object
    ) -> ui.Widget:
        """Append the save controls to the existing Stage Save options group."""
        widget = super().create_setting_widget(label_name, setting_path, setting_type, **kwargs)
        if setting_path == "/persistent/app/file/save/showSaveOptionsAutomatically":
            self.create_setting_widget_combo(
                "Save Behavior", SAVE_BEHAVIOR_SETTING, [PROFILE_DRIVEN_SAVE, DIRECT_LAYER_SAVE]
            )
            with ui.VStack(height=0) as self._profile_row:
                super().create_setting_widget(
                    "Default Save Profile",
                    DEFAULT_SAVE_PROFILE_SETTING,
                    SettingType.STRING,
                    tooltip="JSON transformer profile used when opening a new Save review.",
                )
            self._on_save_behavior_changed()
        return widget

    def _on_save_behavior_changed(self, *_args: object) -> None:
        import carb.settings

        if self._profile_row is not None:
            self._profile_row.visible = (
                carb.settings.get_settings().get_as_string(SAVE_BEHAVIOR_SETTING) != DIRECT_LAYER_SAVE
            )

    def destroy(self) -> None:
        """Release the setting listener when restoring the original Stage page."""
        self._save_behavior_subscription = None
        self._profile_row = None
