# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Hook utilities for menu post-processing."""

import copy
from collections.abc import Callable
from functools import partial

import omni.kit.actions.core
import omni.kit.menu.utils
import omni.ui as ui
from omni.kit.menu.utils import MenuItemDescription


def _get_tool_windows(title: str) -> list[ui.Window]:
    """Find a tool window, including Physics Inspector's selection-dependent titles."""
    if title == "Physics Inspector":
        return [window for window in ui.Workspace.get_windows() if window.title.startswith("Physics Inspector: ")]
    window = ui.Workspace.get_window(title)
    return [window] if window else []


def _is_tool_visible(title: str) -> bool:
    """Return whether any window for this tool is visible."""
    return any(window.visible for window in _get_tool_windows(title))


def _toggle_tool_window(title: str, show_window: Callable[[], None]) -> None:
    """Hide the tool's visible windows, or open it if none are visible."""
    windows = [window for window in _get_tool_windows(title) if window.visible]
    if windows:
        for window in windows:
            window.visible = False
    else:
        show_window()


def _add_kit_window_checks(items: list[MenuItemDescription]) -> None:
    """Adapt Kit tool actions without changing their owning extensions."""
    window_titles = {
        "Simplify Curve": "Animation Curve Simplification",
        "USD TimeSample to Curves": "USD TimeSample to Curves",
        "Physics Inspector": "Physics Inspector",
    }
    for item in items:
        if isinstance(item.sub_menu, list):
            item.sub_menu = [copy.copy(child) for child in item.sub_menu]
            _add_kit_window_checks(item.sub_menu)
        elif item.name in window_titles and item.ticked_fn is None:
            title = window_titles[item.name]
            show_window = item.onclick_fn
            if item.onclick_action:
                registry = omni.kit.actions.core.get_action_registry()
                show_window = partial(registry.execute_action, *item.onclick_action)
            item.ticked = True
            item.ticked_fn = partial(_is_tool_visible, title)
            item.onclick_action = None
            item.onclick_fn = partial(_toggle_tool_window, title, show_window)


class HookMenuHandler:
    """Register a hook to adjust menu item appearance."""

    def __init__(self) -> None:
        omni.kit.menu.utils.add_hook(self.__hook_func)
        self._visibility_callback = ui.Workspace.set_window_visibility_changed_callback(
            lambda title, visible: omni.kit.menu.utils.refresh_menu_items("Tools")
        )

    def shutdown(self) -> None:
        """Remove the menu hook.

        Example:
            .. code-block:: python

                handler = HookMenuHandler()
                handler.shutdown()
        """
        ui.Workspace.remove_window_visibility_changed_callback(self._visibility_callback)
        omni.kit.menu.utils.remove_hook(self.__hook_func)

    def __hook_func(self, merged_menu: dict[str, list[MenuItemDescription]]) -> None:
        """Strip non-Create glyphs and add visibility checks to Kit tool windows.

        Args:
            merged_menu: Mapping of menu names to menu item lists.
        """
        # Work on copies so removing this hook restores the original Kit actions.
        if "Tools" in merged_menu:
            merged_menu["Tools"] = [copy.copy(item) for item in merged_menu["Tools"]]
            _add_kit_window_checks(merged_menu["Tools"])

        for name in merged_menu:
            for i in merged_menu[name].copy():
                # remove all glyphs in all menus expect create
                if name != "Create":
                    i.glyph = None

                # HACK to show all menu items
                # i.show_fn = None
