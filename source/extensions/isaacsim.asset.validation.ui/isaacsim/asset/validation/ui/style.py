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

"""Shared colors, widget styles, and status icons for asset validation."""

import omni.ui as ui

TEXT = 0xFFE3E2E1
MUTED = 0xFFADA9A5
BACKGROUND = 0xFF444444
PANEL = 0xFF343432
DETAILS = PANEL
FIELD = 0xFF242220
ROW = 0xFF282624
GROUP = 0xFF2F2D2B
BORDER = 0xFF403E3B
BLUE = 0xFFF98A00
STATUS_COLORS = {
    "Pass": 0xFF009A57,
    "Fail": 0xFF5863EC,
    "Failure": 0xFF5863EC,
    "Warning": 0xFF00D9FF,
    "Error": 0xFF0089EF,
    "Not implemented": MUTED,
}
SEARCH_GLYPH = "${glyphs}/menu_search.svg"
STATUS_GLYPHS = {
    "Pass": "${glyphs}/check_solid.svg",
    "Fail": "${glyphs}/times_circle.svg",
    "Failure": "${glyphs}/times_circle.svg",
    "Warning": "${glyphs}/Warning_Log.svg",
    "Error": "${glyphs}/Error_Log.svg",
}


def build_icon_slot(glyph: str, color: int) -> ui.Image:
    """Center a 14-pixel shared glyph in a 24-pixel slot.

    Args:
        glyph: Image URL or shared Kit glyph token resolved by the image widget.
        color: Packed Kit tint color.

    Returns:
        Image widget inside the centered slot, which belongs to the current UI context.

    Example:

        .. code-block:: python

            with ui.HStack():
                icon = build_icon_slot("${glyphs}/menu_search.svg", 0xFFFFFFFF)
    """
    with ui.VStack(width=24):
        ui.Spacer()
        with ui.HStack(height=14):
            ui.Spacer(width=5)
            icon = ui.Image(glyph, width=14, height=14, opaque_for_mouse_events=False, style={"color": color})
            ui.Spacer(width=5)
        ui.Spacer()
    return icon


def status_icon(status: str) -> None:
    """Draw a shared Kit status glyph tinted to match its status label.

    Args:
        status: Status label used to choose the glyph and tint. Supported labels are
            ``Pass``, ``Fail``, ``Failure``, ``Warning``, and ``Error``. Other labels,
            including ``Not implemented``, create no widget.

    Example:

        .. code-block:: python

            with ui.HStack():
                status_icon("Pass")
                ui.Label("Passed")
    """
    glyph = STATUS_GLYPHS.get(status)
    if glyph:
        with ui.VStack(width=16):
            ui.Spacer()
            ui.Image(glyph, width=14, height=14, style={"color": STATUS_COLORS[status]})
            ui.Spacer()


STYLE = {
    "Label": {"color": TEXT, "font_size": 14, "font": "${fonts}/NVIDIASans_Md.ttf"},
    "Label::muted": {"color": MUTED},
    "Label::selected_item": {"color": TEXT, "font_size": 18, "font": "${fonts}/NVIDIASans_Bd.ttf"},
    "Label::window_title": {"color": TEXT, "font_size": 16, "font": "${fonts}/NVIDIASans_Md.ttf"},
    "Label::details_heading": {"font_size": 14},
    "Label::action": {"font_size": 14},
    "Button": {"background_color": 0xFF282828, "color": TEXT, "border_radius": 4, "padding": 4},
    "Button:hovered": {"background_color": 0xFF484848},
    "Button:disabled": {"color": 0xFF888888},
    "Button::validate": {"background_color": 0xFF282828, "color": TEXT},
    "Button::validate:disabled": {"background_color": 0xFF777777, "color": TEXT},
    "Button::export": {"background_color": 0xFF282828, "color": TEXT},
    "Button::export_disabled": {"background_color": 0xFF3A3A3A, "color": 0xFF777777},
    "Button::apply_fix_disabled": {"background_color": 0xFF3A3A3A, "color": 0xFF777777},
    "StringField": {
        "background_color": FIELD,
        "color": TEXT,
        "border_radius": 4,
        "padding": 10,
        "font_size": 14,
        "font": "${fonts}/NVIDIASans_Md.ttf",
    },
    "ComboBox": {
        "background_color": FIELD,
        "color": TEXT,
        "border_radius": 4,
        "padding": 10,
        "font_size": 14,
        "font": "${fonts}/NVIDIASans_Md.ttf",
    },
    "TreeView": {"background_color": ROW, "secondary_color": 0xFF403D3A},
    "TreeView:selected": {"background_color": 0xFF3E4144},
    "ScrollingFrame": {"background_color": 0x00000000, "scrollbar_size": 8},
    "ScrollingFrame::results": {"background_color": ROW, "scrollbar_size": 8},
    "Separator": {"color": BORDER, "background_color": BORDER},
}

# Use a minimum text size of 14 throughout the window.
STYLE["Button.Label"] = {"color": TEXT, "font_size": 14, "font": "${fonts}/NVIDIASans_Md.ttf"}
STYLE["Button.Label::validate"] = {"color": TEXT}
STYLE["Button.Label::export"] = {"color": TEXT}
STYLE["Button.Label::export_disabled"] = {"color": 0xFF777777}
STYLE["Button.Label::apply_fix_disabled"] = {"color": 0xFF777777}
