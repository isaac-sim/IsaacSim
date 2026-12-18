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

"""Icon button builders for the MobilityGen user interface.

``ui.Button(image_url=...)`` does not center an icon and a label as a group, nor square
icon-only artwork. Both builders below compose the same three layers instead: a rectangle
for the button background, an explicitly centered icon (and label), and a transparent
``ui.InvisibleButton`` on top that acts as the hit target and carries the enabled state.
"""

from typing import Callable

import omni.ui as ui

from .style import BUILD_HEIGHT, BUTTON_BG, BUTTON_RADIUS, ROW_SPACING, SMALL_ICON_SIZE, icon_url

_TRANSPARENT_STACK = {"HStack": {"background_color": 0x00000000}}


def make_labeled_icon_button(
    text: str,
    icon_name: str,
    clicked_fn: Callable[[], None] | None = None,
    *,
    enabled: bool = True,
    height: int = BUILD_HEIGHT,
    icon_size: int = SMALL_ICON_SIZE,
    spacing: int = ROW_SPACING,
    width: ui.Length = ui.Fraction(1),
    name: str = "",
) -> ui.InvisibleButton:
    """Build a button holding a centered icon and label.

    Args:
        text: Label shown next to the icon.
        icon_name: File name of the icon, as accepted by :func:`.style.icon_url`.
        clicked_fn: Callback invoked when the button is clicked.
        enabled: Whether the button starts enabled.
        height: Height of the button.
        icon_size: Width the icon is fit into.
        spacing: Gap between the icon and the label.
        width: Width of the button.
        name: Widget name, so tests and tooling can address the button.

    Returns:
        The button that owns the click callback and the enabled state.
    """
    with ui.ZStack(width=width, height=height):
        ui.Rectangle(
            width=width,
            height=height,
            style={"background_color": BUTTON_BG, "border_radius": BUTTON_RADIUS},
        )
        with ui.HStack(spacing=0, style=_TRANSPARENT_STACK):
            ui.Spacer()
            with ui.HStack(width=0, height=height, spacing=spacing, style=_TRANSPARENT_STACK):
                ui.Image(
                    icon_url(icon_name),
                    width=icon_size,
                    height=height,
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER,
                    opaque_for_mouse_events=False,
                )
                ui.Label(
                    text,
                    width=0,
                    height=height,
                    alignment=ui.Alignment.CENTER,
                    opaque_for_mouse_events=False,
                )
            ui.Spacer()
        button = ui.InvisibleButton(width=width, height=height, clicked_fn=clicked_fn, enabled=enabled, name=name)
    return button


def make_icon_button(
    icon_name: str,
    clicked_fn: Callable[[], None] | None = None,
    *,
    enabled: bool = True,
    size: int = BUILD_HEIGHT,
    icon_size: int = SMALL_ICON_SIZE,
    name: str = "",
) -> ui.InvisibleButton:
    """Build a square button holding a centered icon.

    Args:
        icon_name: File name of the icon, as accepted by :func:`.style.icon_url`.
        clicked_fn: Callback invoked when the button is clicked.
        enabled: Whether the button starts enabled.
        size: Width and height of the button.
        icon_size: Width and height the icon is fit into. The remaining space is split
            evenly between the four sides of the button.
        name: Widget name, so tests and tooling can address the button.

    Returns:
        The button that owns the click callback and the enabled state.
    """
    padding = max((size - icon_size) // 2, 0)
    with ui.ZStack(width=size, height=size):
        ui.Rectangle(
            width=size,
            height=size,
            style={"background_color": BUTTON_BG, "border_radius": BUTTON_RADIUS},
        )
        with ui.HStack(width=size, height=size, spacing=0, style=_TRANSPARENT_STACK):
            ui.Spacer(width=padding)
            with ui.VStack(width=icon_size, height=size, spacing=0):
                ui.Spacer(height=padding)
                ui.Image(
                    icon_url(icon_name),
                    width=icon_size,
                    height=icon_size,
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                    alignment=ui.Alignment.CENTER,
                    opaque_for_mouse_events=False,
                )
                ui.Spacer(height=padding)
            ui.Spacer(width=padding)
        button = ui.InvisibleButton(width=size, height=size, clicked_fn=clicked_fn, enabled=enabled, name=name)
    return button
