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

"""Regression tests for menu sizing across Kit refreshes."""

import carb.input
import omni.kit.app
import omni.kit.menu.utils as menus
import omni.kit.test
import omni.ui as ui
from isaacsim.gui.menu.menu_delegate import MenuDelegate


class TestMenuWidth(omni.kit.test.AsyncTestCase):
    """Keep empty shortcut labels from changing the width of an open menu."""

    async def test_width_after_refresh(self) -> None:
        """Exercise real menu refreshes, including adding and clearing a shortcut."""
        name = "Width Regression"
        description = menus.MenuItemDescription(name="Menu refresh width regression")
        app = omni.kit.app.get_app()

        # Other extensions can rebuild the application's menu bar during a layout update.
        window = ui.Window(name)
        self.addCleanup(window.destroy)
        with window.frame:
            creator = menus.AppMenu(menu_bar=ui.MenuBar())
        self.addCleanup(creator.destroy)
        # This menu is created after Kit has sent the app-ready event.
        creator.ready_state = menus.MenuState.Created
        creator.add_menu_items([description], name, menu_index=0, can_rebuild_menus=True, delegate=MenuDelegate())
        menu = creator._main_menus["Width_Regression"]
        self.addCleanup(menu.hide)
        menu.tear_at(100, 100)
        await app.next_update_async()
        item = creator._active_menus["Width_Regression_Menu_refresh_width_regression"]
        initial_width = item.computed_width
        self.assertGreater(initial_width, 0)

        # Cover both the first refresh and a repeat with the blank shortcut already present.
        for _ in range(2):
            creator.refresh_menu_items(name)
            await app.next_update_async()
            self.assertFalse(item.hotkey_text.strip())
            self.assertAlmostEqual(item.computed_width, initial_width, delta=1)

        description.set_hotkey((carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL, carb.input.KeyboardInput.K))
        creator.refresh_menu_items(name)
        await app.next_update_async()
        self.assertEqual(item.hotkey_text.strip().upper(), "CTRL + K")
        self.assertGreater(item.computed_width, initial_width)

        description.set_hotkey(None)
        creator.refresh_menu_items(name)
        await app.next_update_async()
        self.assertFalse(item.hotkey_text.strip())
        self.assertAlmostEqual(item.computed_width, initial_width, delta=1)
