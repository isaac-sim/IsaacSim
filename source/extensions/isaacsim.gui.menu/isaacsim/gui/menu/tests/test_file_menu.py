# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Tests for the File menu items registered on stage close."""

from unittest.mock import Mock, patch

import carb.settings
import omni.kit.actions.core
import omni.kit.app
import omni.kit.menu.utils
import omni.kit.test
import omni.usd
from isaacsim.gui.menu import register_save_handler
from omni.kit.menu.utils import MenuItemDescription

SAMPLE_SCENES_SETTING = "/exts/isaacsim.gui.menu/sampleScenes"
DISABLE_SAMPLE_MENU_SETTING = "/exts/isaacsim.gui.menu/disableSampleMenu"


class TestFileMenu(omni.kit.test.AsyncTestCase):
    """Tests that rebuilding the File menu on stage close replaces its items instead of adding more."""

    async def setUp(self) -> None:
        """Open a new stage, so that every stage cycle in a test closes an open stage."""
        super().setUp()
        self.assertTrue(omni.usd.get_context().new_stage())
        await omni.kit.app.get_app().next_update_async()

    async def test_interactive_save_action_consumes_or_delegates_once(self) -> None:
        """Exercise the real action registry without writing any stage files."""
        from omni.kit.window.file.file_window import FileUtils

        handler = Mock(return_value=True)
        with patch.object(FileUtils, "save", autospec=True) as native:
            release = register_save_handler(handler)
            try:
                omni.kit.actions.core.execute_action("isaacsim.gui.menu.file_menu", "save")
                omni.kit.actions.core.execute_action("isaacsim.gui.menu.file_menu", "save")
                self.assertEqual(handler.call_count, 2)
                native.assert_not_called()
                handler.return_value = False
                omni.kit.actions.core.execute_action("isaacsim.gui.menu.file_menu", "save")
                native.assert_called_once()
            finally:
                release()

    async def test_save_bindings_preserve_native_alternatives(self) -> None:
        """Menu and hotkey share Save while Save As/options keep native actions."""
        save = self._get_file_menu_items("Save")
        self.assertEqual(len(save), 1)
        self.assertEqual(save[0].onclick_action, ("isaacsim.gui.menu.file_menu", "save"))
        self.assertEqual(save[0].hotkey, (carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL, carb.input.KeyboardInput.S))
        self.assertEqual(self._get_file_menu_items("Save As...")[0].onclick_action, ("omni.kit.window.file", "save_as"))
        self.assertEqual(
            self._get_file_menu_items("Save With Options")[0].onclick_action,
            ("omni.kit.window.file", "save_with_options"),
        )

    async def test_build_file_menu_replaces_items_on_stage_close(self) -> None:
        """Check that repeated stage close and create keeps the number of File menu registrations constant."""
        list_count = len(self._get_file_menu_lists())
        new_items = self._get_file_menu_items("New")
        self.assertGreater(len(new_items), 0)

        await self._cycle_stage(count=3)

        self.assertEqual(len(self._get_file_menu_lists()), list_count)
        rebuilt_new_items = self._get_file_menu_items("New")
        self.assertEqual(len(rebuilt_new_items), len(new_items))
        # `new_items` keeps the earlier items alive, so an identity check proves the menu was rebuilt.
        self.assertFalse(
            any(rebuilt is item for rebuilt in rebuilt_new_items for item in new_items),
            "File menu was not rebuilt on stage close",
        )

    async def test_build_sample_menu_replaces_and_removes_samples(self) -> None:
        """Check that the Samples submenu is registered once across rebuilds and removed when disabled."""
        settings = carb.settings.get_settings()
        original_sample_scenes = settings.get(SAMPLE_SCENES_SETTING)
        original_disable_sample_menu = settings.get(DISABLE_SAMPLE_MENU_SETTING)
        try:
            settings.set_bool(DISABLE_SAMPLE_MENU_SETTING, False)
            settings.set_string_array(SAMPLE_SCENES_SETTING, ["sample_scene.usd"])
            await self._cycle_stage(count=2)
            self.assertEqual(len(self._get_file_menu_items("Samples")), 1)

            settings.set_bool(DISABLE_SAMPLE_MENU_SETTING, True)
            await self._cycle_stage()
            self.assertEqual(len(self._get_file_menu_items("Samples")), 0)
        finally:
            if original_sample_scenes is None:
                settings.destroy_item(SAMPLE_SCENES_SETTING)
            else:
                settings.set_string_array(SAMPLE_SCENES_SETTING, list(original_sample_scenes))
            if original_disable_sample_menu is None:
                settings.destroy_item(DISABLE_SAMPLE_MENU_SETTING)
            else:
                settings.set_bool(DISABLE_SAMPLE_MENU_SETTING, bool(original_disable_sample_menu))
            await self._cycle_stage()

    async def _cycle_stage(self, count: int = 1) -> None:
        """Close the stage and create a new one; each close rebuilds the File menu.

        Args:
            count: Number of close and create cycles.
        """
        app = omni.kit.app.get_app()
        usd_context = omni.usd.get_context()
        for _ in range(count):
            self.assertTrue(usd_context.close_stage())
            self.assertTrue(usd_context.new_stage())
            await app.next_update_async()
            await app.next_update_async()

    def _get_file_menu_lists(self) -> list[list[MenuItemDescription]]:
        """Return the item lists registered with the File menu.

        Returns:
            Registered File menu lists, one per `add_menu_items` call still in effect.
        """
        menu_defs, _, _ = omni.kit.menu.utils.get_instance().get_menu_data()
        return menu_defs.get("File", [])

    def _get_file_menu_items(self, name: str) -> list[MenuItemDescription]:
        """Return the registered top-level File menu items with the given name.

        Args:
            name: Menu item name.

        Returns:
            Matching items across all registered File menu lists.
        """
        return [item for menu_list in self._get_file_menu_lists() for item in menu_list if item.name == name]
