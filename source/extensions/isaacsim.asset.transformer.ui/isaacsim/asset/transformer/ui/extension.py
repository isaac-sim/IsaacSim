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

"""Extension entry point for the Asset Transformer UI."""

__all__ = ["AssetTransformerUiExtension"]

import carb
import carb.settings
import omni.ext
import omni.kit.menu.utils
from omni.kit.menu.utils import MenuHelperExtensionFull, MenuItemDescription
from omni.kit.window.preferences import get_page_list, register_page, unregister_page

from .authoring_inspector import LayerStackInspector, register_authoring_commands, unregister_authoring_commands
from .save_preferences import AssetTransformerSavePreferences
from .save_review import SaveCoordinator, _built_in_profile_path
from .save_settings import DEFAULT_SAVE_PROFILE_SETTING, PROFILE_DRIVEN_SAVE, SAVE_BEHAVIOR_SETTING
from .window import AssetTransformerWindow

BROWSER_MENU_ROOT = "Window"
SETTING_ROOT = "/exts/isaacsim.asset.transformer/"
SETTING_VISIBLE_AFTER_STARTUP = SETTING_ROOT + "visible_after_startup"
EXTENSION_NAME = "Isaac Sim Asset Transformer"


class AssetTransformerUiExtension(omni.ext.IExt, MenuHelperExtensionFull):
    """Kit extension that registers the Asset Transformer window and menu entry."""

    EXTENSION_NAME = "Asset Transformer"
    """The display name for the Asset Transformer extension shown in the UI menu."""

    def on_startup(self, ext_id: str) -> None:
        """Initialize the extension and register the menu entry.

        Args:
            ext_id: Extension identifier provided by the extension manager.
        """
        register_authoring_commands()
        carb.settings.get_settings().set_default_string(SAVE_BEHAVIOR_SETTING, PROFILE_DRIVEN_SAVE)
        carb.settings.get_settings().set_default_string(DEFAULT_SAVE_PROFILE_SETTING, str(_built_in_profile_path()))
        self.menu_startup(
            lambda: AssetTransformerWindow(),
            AssetTransformerUiExtension.EXTENSION_NAME,
            AssetTransformerUiExtension.EXTENSION_NAME,
            "Tools/Robotics",
        )

        self._save_coordinator = SaveCoordinator()
        self._original_stage_preferences = next(page for page in get_page_list() if page._title == "Stage")
        unregister_page(self._original_stage_preferences)
        self._preferences_page = register_page(AssetTransformerSavePreferences())
        self._layer_stack = LayerStackInspector()
        self._layer_stack_menu = [
            MenuItemDescription(name="Layer Stack", onclick_fn=lambda: self._layer_stack.show(True))
        ]
        omni.kit.menu.utils.add_menu_items(self._layer_stack_menu, "Window")

        visible = carb.settings.get_settings().get_as_bool(SETTING_VISIBLE_AFTER_STARTUP)
        if visible:
            self.show_window(None, True, 0)

    def on_shutdown(self) -> None:
        """Clean up resources and unregister the menu entry."""
        omni.kit.menu.utils.remove_menu_items(self._layer_stack_menu, "Window")
        unregister_page(self._preferences_page)
        self._preferences_page.destroy()
        register_page(self._original_stage_preferences)
        self._layer_stack.destroy()
        self._save_coordinator.destroy()
        unregister_authoring_commands()
        self.menu_shutdown()
