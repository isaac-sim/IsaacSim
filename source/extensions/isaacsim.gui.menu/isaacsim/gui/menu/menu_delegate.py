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

"""Shared appearance for Isaac Sim menus."""

import omni.ui as ui
from omni.kit.menu.utils import IconMenuDelegate


class MenuDelegate(IconMenuDelegate):
    """Keep separator spacing consistent and ignore empty shortcut labels."""

    def build_item(self, item: ui.Widget) -> None:
        """Draw labeled separators with consistent spacing."""
        if isinstance(item, ui.Separator) and item.text:
            with ui.HStack(height=self.SEPARATOR_SIZE[0]):
                ui.Spacer(width=self.SEPARATOR_SIZE[1])
                ui.Label(item.text, width=0, style={"color": self.COLOR_SEPARATOR})
                ui.Spacer(width=self.MENU_TITLE_TEXT_SPACER[0])
                ui.Line(style={"color": self.COLOR_SEPARATOR})
                ui.Spacer(width=self.SEPARATOR_SIZE[-1])
        else:
            super().build_item(item)

    def _build_item_hotkey(self, item: ui.MenuItem) -> None:
        """Draw a shortcut label only when it contains text."""
        # Kit prefixes even empty shortcuts with spaces during refresh. Its default
        # renderer treats those as a shortcut and adds a 100px label plus padding.
        if item.hotkey_text.strip():
            super()._build_item_hotkey(item)
