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

"""Layout metrics and the OmniUI stylesheet shared by the MobilityGen user interface."""

import pathlib
from typing import Final

import omni.kit.app
import omni.ui as ui

EXTENSION_FOLDER_PATH: Final[pathlib.Path] = pathlib.Path(
    omni.kit.app.get_app().get_extension_manager().get_extension_path_by_module(__name__)
)
ICONS_PATH: Final[str] = (EXTENSION_FOLDER_PATH / "icons").as_posix()

# Colors. omni.ui packs colors as 0xAABBGGRR, so the byte order is reversed relative to CSS.
CONTENT_BG: Final[int] = 0xFF24211F
PANEL_BG: Final[int] = 0xFF454545
PARAMETER_PANEL_BG: Final[int] = 0xFF303030
FIELD_BG: Final[int] = 0xFF24211F
BUTTON_BG: Final[int] = 0xFF202020
BUTTON_HOVERED_BG: Final[int] = 0xFF2A2A2A
BUTTON_DISABLED_BG: Final[int] = 0xFF3A3A3A
TAB_ACTIVE_BG: Final[int] = 0xFF767676
TAB_INACTIVE_BG: Final[int] = 0xFF212121
TAB_HOVERED_BG: Final[int] = 0xFF5A5A5A
LABEL_COLOR: Final[int] = 0xFFD8D8D8
SUBDUED_TEXT: Final[int] = 0xFFC6C6C6
DISABLED_TEXT: Final[int] = 0xFF666666
PROGRESS_COLOR: Final[int] = 0xFFE39724  # Isaac Sim step blue, #2497E3

# Metrics, in pixels.
WINDOW_WIDTH: Final[int] = 520
WINDOW_HEIGHT: Final[int] = 560
WINDOW_PADDING: Final[int] = 4
LABEL_WIDTH: Final[int] = 200
CONTROL_HEIGHT: Final[int] = 24
TAB_HEIGHT: Final[int] = 28
TAB_MARGIN: Final[int] = 9
BUILD_HEIGHT: Final[int] = 28
ICON_BUTTON_SIZE: Final[int] = 22
SMALL_ICON_SIZE: Final[int] = 20
ROW_SPACING: Final[int] = 8
SECTION_SPACING: Final[int] = 6
PANEL_PADDING: Final[int] = 6
PANEL_RADIUS: Final[int] = 4
PANEL_ROW_SPACING: Final[int] = 8
BUTTON_RADIUS: Final[int] = 2
CHECKBOX_SIZE: Final[int] = 14
PROGRESS_HEIGHT: Final[int] = 8
PROGRESS_RADIUS: Final[int] = 4
BUILD_PROGRESS_HEIGHT: Final[int] = 32
BUILD_STATUS_HEIGHT: Final[int] = 18
EMPTY_STATE_TOP_SPACING: Final[int] = 48
EMPTY_STATE_BODY_WIDTH: Final[int] = 480

FONT_SIZE: Final[int] = 14
EMPTY_STATE_TITLE_FONT_SIZE: Final[int] = 20


def icon_url(name: str) -> str:
    """Build the image URL of an icon shipped with the extension.

    Args:
        name: File name of the icon, including its extension (e.g. ``"record.svg"``).

    Returns:
        Absolute path to the icon, usable as an OmniUI ``image_url``.
    """
    return f"{ICONS_PATH}/{name}"


def get_style() -> dict:
    """Build the stylesheet applied to the MobilityGen window.

    Entries keyed by a widget type name (e.g. ``"Button"``) apply to every widget of that
    type. The remaining entries are selected per widget through ``style_type_name_override``.

    Returns:
        The stylesheet, in the format expected by ``omni.ui`` widgets.
    """
    return {
        "Window": {"background_color": CONTENT_BG},
        "Frame": {"background_color": CONTENT_BG},
        "VStack": {"background_color": CONTENT_BG},
        "HStack": {"background_color": CONTENT_BG},
        "Label": {"color": LABEL_COLOR, "font_size": FONT_SIZE},
        "StringField": {
            "background_color": FIELD_BG,
            "color": SUBDUED_TEXT,
            "font_size": FONT_SIZE,
            "margin": 0,
            "padding": 4,
        },
        "StringField:disabled": {"color": LABEL_COLOR},
        "ComboBox": {
            "background_color": BUTTON_BG,
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "margin": 0,
            "padding_height": 4,
            "padding_width": 4,
            "border_radius": BUTTON_RADIUS,
        },
        "Button": {
            "background_color": BUTTON_BG,
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "margin": 0,
            "padding": 4,
            "border_radius": BUTTON_RADIUS,
        },
        "Button:hovered": {"background_color": BUTTON_HOVERED_BG},
        "Button:disabled": {"background_color": BUTTON_DISABLED_BG, "color": DISABLED_TEXT},
        "row_label": {
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "alignment": ui.Alignment.LEFT_CENTER,
        },
        "value": {
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "alignment": ui.Alignment.LEFT_CENTER,
        },
        "tab": {
            "background_color": TAB_INACTIVE_BG,
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "border_radius": BUTTON_RADIUS,
            "margin": 0,
            "padding": 4,
        },
        "tab:hovered": {"background_color": TAB_HOVERED_BG},
        "tab:selected": {"background_color": TAB_ACTIVE_BG, "color": LABEL_COLOR},
        "build": {
            "background_color": BUTTON_BG,
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "border_radius": BUTTON_RADIUS,
        },
        "build_status": {
            "color": SUBDUED_TEXT,
            "font_size": FONT_SIZE,
            "alignment": ui.Alignment.LEFT_CENTER,
        },
        "build_progress_track": {
            "background_color": BUTTON_BG,
            "border_radius": PROGRESS_RADIUS,
        },
        "build_progress_fill": {
            "background_color": PROGRESS_COLOR,
            "border_radius": PROGRESS_RADIUS,
        },
        "omap_preview": {"background_color": PANEL_BG, "border_radius": PANEL_RADIUS},
        "empty_state_title": {
            "color": LABEL_COLOR,
            "font_size": EMPTY_STATE_TITLE_FONT_SIZE,
            "alignment": ui.Alignment.CENTER,
        },
        "empty_state_body": {
            "color": LABEL_COLOR,
            "font_size": FONT_SIZE,
            "alignment": ui.Alignment.CENTER,
        },
    }
