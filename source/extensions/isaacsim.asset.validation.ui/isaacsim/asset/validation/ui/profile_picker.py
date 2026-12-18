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

"""Anchored searchable profile selection following the Asset Transformer combo pattern."""

from __future__ import annotations

import asyncio
from collections.abc import Callable

import carb.eventdispatcher
import carb.input
import omni.appwindow
import omni.kit.app
import omni.ui as ui
from isaacsim.asset.validation.ui.style import GROUP, MUTED, PANEL, SEARCH_GLYPH, STYLE, TEXT, build_icon_slot

PICKER_TITLE = "Select SimReady Profile"


class ProfilePicker(ui.Window):
    """Choose a profile without changing the active configuration while searching.

    Args:
        profiles: Permitted profile IDs paired with their configured display names.
        selected_id: Currently selected profile ID.
        select_fn: Callback invoked only when a result is selected.
        anchor: Collapsed profile field that anchors the search popup.
        popup: Use transparent modal ownership when hosted inside a modal window.
    """

    def __init__(
        self,
        profiles: tuple[tuple[str, str], ...],
        selected_id: str | None,
        select_fn: Callable[[str], None],
        anchor: ui.Widget,
        *,
        popup: bool = False,
    ) -> None:
        super().__init__(
            PICKER_TITLE,
            width=max(100, anchor.computed_width + 8),
            height=128,
            visible=False,
            flags=(ui.WINDOW_FLAGS_MODAL if popup else 0)
            | ui.WINDOW_FLAGS_NO_TITLE_BAR
            | ui.WINDOW_FLAGS_NO_MOVE
            | ui.WINDOW_FLAGS_NO_DOCKING
            | ui.WINDOW_FLAGS_NO_SAVED_SETTINGS
            | ui.WINDOW_FLAGS_NO_RESIZE
            | ui.WINDOW_FLAGS_NO_SCROLLBAR,
        )
        self._mouse = None
        self._mouse_subscription = None
        self._anchor = anchor
        self._anchor_geometry = self._read_anchor_geometry()
        self._has_focus = False
        self._anchor_subscription = None
        self._profiles = profiles
        self._selected_id = selected_id
        self._select_fn: Callable[[str], None] | None = select_fn
        self._query_model = ui.SimpleStringModel("")
        self._matches = profiles
        self._highlighted = 0
        self._row_backgrounds: dict[str, ui.Rectangle] = {}
        self._selection_icon: ui.Image | None = None
        self._row_buttons: dict[str, ui.InvisibleButton] = {}
        self._query_subscription = self._query_model.subscribe_value_changed_fn(self._on_query_changed)
        self._focus_task: asyncio.Task | None = None
        self.frame.style = {**STYLE, "Window": {"secondary_background_color": 0}} if popup else STYLE
        if popup:
            self._mouse = omni.appwindow.get_default_app_window().get_mouse()
            # Observe the pointer before native modal UI consumes outside clicks.
            self._mouse_subscription = carb.input.acquire_input_interface().subscribe_to_input_events(
                lambda event: self._on_mouse_event(event.event), device=self._mouse, order=-10000
            )
        with self.frame:
            with ui.VStack(spacing=4):
                with ui.HStack(height=22, spacing=0):
                    self._query_field = ui.StringField(
                        self._query_model,
                        height=22,
                        identifier="simready_profile_search",
                        tooltip="Search profile names or IDs",
                        style={"padding": 4},
                    )
                    self._query_search_icon = build_icon_slot(SEARCH_GLYPH, MUTED)
                with ui.ScrollingFrame(
                    height=94,
                    horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                ) as self._scroll_frame:
                    self._results_frame = ui.Frame()
                    self._results_frame.set_build_fn(self._build_results)
        self._resize_and_position()
        self.set_key_pressed_fn(self._on_key_pressed)
        self.set_visibility_changed_fn(self._on_visibility_changed)
        self.set_focused_changed_fn(self._on_focused_changed)
        self._anchor_subscription = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=self._on_update,
            observer_name="SimReady profile popup anchor",
        )
        self.visible = True
        self._focus_task = asyncio.ensure_future(self._focus_search())

    def _read_anchor_geometry(self) -> tuple[float, float, float, float]:
        return (
            self._anchor.screen_position_x,
            self._anchor.screen_position_y,
            self._anchor.computed_width,
            self._anchor.computed_height,
        )

    def _resize_and_position(self) -> None:
        """Overlay search on the collapsed field and clamp its results to the application."""
        result_height = min(5, len(self._matches)) * 48 - 2 if self._matches else 32
        self._scroll_frame.height = ui.Pixel(result_height)
        self.height = result_height + 34
        viewport_width = ui.Workspace.get_main_window_width()
        viewport_height = ui.Workspace.get_main_window_height()
        x, y, width, height = self._anchor_geometry
        self.width = min(width + 8, viewport_width)
        self.position_x = max(0, min(x - 4, viewport_width - self.width))
        below = y - 4
        above = y + height + 4 - self.height
        self.position_y = max(
            0, min(below if below + self.height <= viewport_height else above, viewport_height - self.height)
        )

    def _on_mouse_event(self, event: carb.input.MouseEvent) -> bool:
        if self._has_focus and self.visible and event.type == carb.input.MouseEventType.LEFT_BUTTON_DOWN:
            scale = ui.Workspace.get_dpi_scale() or 1.0
            coordinates = carb.input.acquire_input_interface().get_mouse_coords_pixel(self._mouse)
            x, y = (coordinate / scale for coordinate in coordinates)
            if not (
                self.position_x <= x <= self.position_x + self.width
                and self.position_y <= y <= self.position_y + self.height
            ):
                self.close()
        return True

    def _on_update(self, event: object) -> None:
        if self.visible and self._read_anchor_geometry() != self._anchor_geometry:
            self.close()

    def _on_focused_changed(self, focused: bool) -> None:
        """Dismiss on an outside click using the Asset Transformer dropdown pattern."""
        if focused:
            self._has_focus = True
        elif self._has_focus and self.visible:
            self.close()

    async def _focus_search(self) -> None:
        """Focus the editable search field after native popup creation."""
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        if self.visible:
            self.focus()
            self._query_field.focus_keyboard()

    def _on_query_changed(self, model: ui.SimpleStringModel) -> None:
        query = model.as_string.strip().casefold()
        self._matches = tuple(
            (profile_id, label) for profile_id, label in self._profiles if query in f"{label} {profile_id}".casefold()
        )
        self._highlighted = 0
        self._scroll_frame.scroll_y = 0
        self._resize_and_position()
        self._results_frame.rebuild()

    def _build_results(self) -> None:
        self._row_buttons.clear()
        self._row_backgrounds.clear()
        self._selection_icon = None
        with ui.VStack(height=0, spacing=2):
            if not self._matches:
                ui.Label(
                    "No profiles match your search.",
                    height=32,
                    name="muted",
                    identifier="simready_profile_no_matches",
                )
            for index, (profile_id, label) in enumerate(self._matches):
                with ui.ZStack(height=46):
                    self._row_backgrounds[profile_id] = ui.Rectangle(
                        style={
                            "background_color": GROUP if index == self._highlighted else PANEL,
                            "border_radius": 4,
                        }
                    )
                    with ui.HStack():
                        ui.Spacer(width=8)
                        with ui.VStack(spacing=0):
                            ui.Spacer(height=4)
                            ui.Label(label, height=20, elided_text=True, tooltip=label, style={"color": TEXT})
                            ui.Label(
                                profile_id, height=18, elided_text=True, tooltip=profile_id, style={"color": MUTED}
                            )
                            ui.Spacer(height=4)
                        if profile_id == self._selected_id:
                            self._selection_icon = build_icon_slot("${glyphs}/check_solid.svg", 0xFFFFFFFF)
                            self._selection_icon.set_tooltip("Current profile")
                        ui.Spacer(width=8)
                    self._row_buttons[profile_id] = ui.InvisibleButton(
                        clicked_fn=lambda profile_id=profile_id: self._select(profile_id),
                        identifier=f"simready_profile_result_{profile_id}",
                    )

    def _select(self, profile_id: str) -> None:
        if self._select_fn is not None:
            select_fn = self._select_fn
            self.close()
            select_fn(profile_id)

    def _on_key_pressed(self, key: int, flags: int, down: bool) -> None:
        if not down or not self.visible:
            return
        key = carb.input.KeyboardInput(key)
        if key == carb.input.KeyboardInput.ESCAPE:
            self.close()
        elif key in (carb.input.KeyboardInput.ENTER, carb.input.KeyboardInput.NUMPAD_ENTER):
            if self._matches:
                self._select(self._matches[self._highlighted][0])
        elif key in (carb.input.KeyboardInput.UP, carb.input.KeyboardInput.DOWN) and self._matches:
            delta = 1 if key == carb.input.KeyboardInput.DOWN else -1
            self._highlighted = (self._highlighted + delta) % len(self._matches)
            for profile_id, background in self._row_backgrounds.items():
                background.style = {
                    "background_color": GROUP if profile_id == self._matches[self._highlighted][0] else PANEL,
                    "border_radius": 4,
                }
            button = self._row_buttons.get(self._matches[self._highlighted][0])
            if button is not None:
                top = button.screen_position_y - self._scroll_frame.screen_position_y
                if top < 0:
                    self._scroll_frame.scroll_y += top
                elif top + button.computed_height > self._scroll_frame.computed_height:
                    self._scroll_frame.scroll_y += top + button.computed_height - self._scroll_frame.computed_height

    def _on_visibility_changed(self, visible: bool) -> None:
        if not visible:
            self.close()

    def close(self) -> None:
        """Dismiss transient search without committing a profile.

        Example:

            .. code-block:: python

                picker.close()
        """
        self.set_visibility_changed_fn(None)
        self.set_focused_changed_fn(None)
        self._anchor_subscription = None
        if self._mouse_subscription is not None:
            carb.input.acquire_input_interface().unsubscribe_to_input_events(self._mouse_subscription)
            self._mouse_subscription = None
        self._mouse = None
        self.visible = False
        self._select_fn = None
        self._query_subscription = None
        if self._focus_task is not None and not self._focus_task.done():
            self._focus_task.cancel()
        self._focus_task = None

    def destroy(self) -> None:
        """Release owned tasks, callbacks, and native popup resources.

        Example:

            .. code-block:: python

                picker.destroy()
        """
        self.close()
        self.set_key_pressed_fn(None)
        self._row_buttons.clear()
        self._row_backgrounds.clear()
        super().destroy()
