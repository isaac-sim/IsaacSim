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

"""Render profile validation result rows."""

from __future__ import annotations

from collections.abc import Callable, Sequence

import omni.ui as ui
from isaacsim.asset.validation.ui.style import BORDER, GROUP, MUTED, ROW, STATUS_COLORS, TEXT, status_icon

from .controller import RequirementStatus
from .result_model import FeatureItem, FindingItem, RequirementItem, ResultItem


class ResultsTreeDelegate(ui.AbstractItemDelegate):
    """Delegate that emphasizes status and hierarchy in validation results."""

    toggle_fn: Callable[[ResultItem, bool, bool], None] | None = None

    def __init__(self) -> None:
        super().__init__()
        self._backgrounds: dict[ResultItem, list[ui.Rectangle]] = {}
        self._selection: set[ResultItem] = set()

    def set_selection(self, items: Sequence[ResultItem]) -> None:
        """Update row highlights to match the tree selection.

        Args:
            items: Selected tree items. An empty sequence clears every row highlight.

        Example:

            .. code-block:: python

                delegate.set_selection(tree_view.selection)
        """
        self._selection = set(items)
        for item, backgrounds in self._backgrounds.items():
            color = 0xFF3E4144 if item in self._selection else GROUP if isinstance(item, FeatureItem) else ROW
            for background in backgrounds:
                background.style = {"background_color": color}

    def reset(self) -> None:
        """Release row widgets before rebuilding the result model.

        Clear retained row backgrounds and selection highlights before the tree rebuilds.

        Example:

            .. code-block:: python

                delegate.reset()
                model.update(results)
        """
        self._backgrounds.clear()
        self._selection.clear()

    def _background(self, item: ResultItem) -> None:
        color = 0xFF3E4144 if item in self._selection else GROUP if isinstance(item, FeatureItem) else ROW
        background = ui.Rectangle(style={"background_color": color})
        self._backgrounds.setdefault(item, []).append(background)

    def build_header(self, column_id: int = 0) -> None:
        """Build a result table header.

        Args:
            column_id: Column being rendered.
        """
        with ui.ZStack(height=36):
            ui.Rectangle(style={"background_color": ROW})
            with ui.HStack():
                ui.Spacer(width=16)
                ui.Label(
                    ("Requirement / Finding", "Status", "Rule / Location")[column_id],
                    style={"color": MUTED, "font_size": 14, "font": "${fonts}/NVIDIASans_Rg.ttf"},
                )

    def build_branch(
        self,
        model: ui.AbstractItemModel,
        item: ResultItem,
        column_id: int,
        level: int,
        expanded: bool,
    ) -> None:
        """Build the expand and collapse control for a tree row.

        Args:
            model: Tree item model.
            item: Item being rendered.
            column_id: Column being rendered.
            level: Tree indentation level.
            expanded: Whether the item is expanded.
        """
        if column_id != 0:
            return
        with ui.ZStack(width=0, height=48):
            self._background(item)
            with ui.HStack(width=0):
                ui.Spacer(width=16 + 16 * level)
                if model.get_item_children(item):
                    with ui.VStack(width=12):
                        ui.Spacer()
                        caret = ui.Triangle(
                            width=8,
                            height=8,
                            alignment=ui.Alignment.CENTER_BOTTOM if expanded else ui.Alignment.RIGHT_CENTER,
                            style={"background_color": MUTED},
                        )
                        caret.set_mouse_pressed_fn(
                            lambda x, y, button, modifiers: (
                                self.toggle_fn(item, not expanded, False) if button == 0 and self.toggle_fn else None
                            )
                        )
                        ui.Spacer()
                else:
                    ui.Spacer(width=14)
                ui.Spacer(width=4)

    def build_widget(
        self,
        model: ui.AbstractItemModel,
        item: ResultItem,
        column_id: int,
        level: int,
        expanded: bool,
    ) -> None:
        """Build one result tree cell.

        Args:
            model: Tree item model.
            item: Item being rendered.
            column_id: Column being rendered.
            level: Tree indentation level.
            expanded: Whether the item is expanded.
        """
        value = model.get_item_value_model(item, column_id).get_value_as_string()
        style: dict[str, object] = {"color": TEXT}
        status = ""
        if isinstance(item, FeatureItem):
            if column_id == 1:
                priority = (
                    RequirementStatus.ERROR,
                    RequirementStatus.FAIL,
                    RequirementStatus.WARNING,
                    RequirementStatus.NOT_IMPLEMENTED,
                    RequirementStatus.PASS,
                )
                status = next(
                    (entry.value for entry in priority if any(result.status is entry for result in item.results)), ""
                )
                value = f"{status}: {sum(result.status.value == status for result in item.results)}"
            if column_id != 0:
                style["color"] = MUTED
        elif isinstance(item, RequirementItem):
            if column_id == 1:
                status = item.result.status.value
                style["color"] = STATUS_COLORS[status]
            elif column_id == 2:
                style["color"] = TEXT
        elif isinstance(item, FindingItem):
            status = item.issue.severity.name.title() if column_id == 1 and item.issue.severity is not None else ""
            style["color"] = STATUS_COLORS.get(status, TEXT) if column_id == 1 else MUTED if column_id == 2 else TEXT
        with ui.ZStack(height=48):
            self._background(item)
            with ui.VStack(spacing=0):
                with ui.HStack(spacing=8):
                    if column_id != 0:
                        ui.Spacer(width=8)
                    if column_id == 1:
                        status_icon(status)
                    ui.Label(value, elided_text=True, tooltip=value, style=style)
                    ui.Spacer(width=8)
                ui.Rectangle(height=1, style={"background_color": BORDER})
