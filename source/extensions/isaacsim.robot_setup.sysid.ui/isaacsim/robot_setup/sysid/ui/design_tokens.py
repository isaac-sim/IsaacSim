# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Visual tokens translated from the approved Figma frames and Kit patterns."""

from dataclasses import dataclass

from omni.ui import color as cl

WINDOW_WIDTH = 1000
WINDOW_HEIGHT = 1200

SPACE_XXS = 4
SPACE_XS = 8
SPACE_SM = 12
SPACE_MD = 16
SPACE_LG = 24
SPACE_XL = 32
PAGE_INSET = SPACE_LG

# Semantic proximity relationships. Parent stacks own these gaps so the
# page hierarchy remains consistent even when controls are reordered.
SPACE_INLINE = SPACE_XS
SPACE_WINDOW_TOP_TO_TITLE = SPACE_MD
SPACE_TITLE_TO_TABS = SPACE_MD
SPACE_TABS_TO_PAGE_HEADING = SPACE_XS
SPACE_SECTION_HEADING_TO_CHILD = SPACE_SM
SPACE_SUBSECTION_HEADING_TO_CONTENT = SPACE_SM
SPACE_GROUP_LABEL_TO_OPTIONS = SPACE_XS
SPACE_RADIO_OPTION_TO_OPTION = SPACE_XXS
SPACE_CONTROL_TO_CONTROL = SPACE_SM
SPACE_SUBSECTION_TO_SUBSECTION = SPACE_LG
SPACE_PAGE_TO_SECTION = SPACE_LG
SPACE_SECTION_TO_SECTION = SPACE_XL
SPACE_VIEWPORT_TO_FOLLOWING_SECTION = SPACE_LG
SPACE_SECTION_COLUMN_GAP = SPACE_LG
SPACE_COMPACT_LIST_HORIZONTAL_INSET = SPACE_XS
SPACE_COMPACT_LIST_VERTICAL_INSET = SPACE_XS

CONTROL_HEIGHT = 24
TAB_HEIGHT = 44
LABEL_WIDTH = 160
STATUS_WIDTH = 18

BG_APP = cl("#2B2B2B")
BG_FOOTER = cl("#303030")
BG_FIELD = cl("#202020")
BG_HOVER = cl("#303030")
BG_DISABLED = cl("#202020")

BORDER = cl("#454545")
FOOTER_BORDER = cl("#5E5E5E")
DIVIDER = cl("#5E5E5E")
ACCENT = cl("#1DA6E1")

TEXT_PRIMARY = cl("#E6E6E6")
TEXT_SECONDARY = cl("#C6C6C6")
TEXT_FIELD = cl("#D8D8D8")
TEXT_MUTED = cl("#8F8F8F")
TEXT_DISABLED = cl("#666666")
TEXT_ERROR = cl("#C58420")
TEXT_SUCCESS = cl("#B6E95D")

FONT_REGULAR = "${fonts}/NVIDIASans_Rg.ttf"
FONT_MEDIUM = "${fonts}/NVIDIASans_Md.ttf"
FONT_BOLD = "${fonts}/NVIDIASans_Bd.ttf"

HELPER_TEXT_STYLE = "Helper"
_FONT_PATHS = {
    "Regular": FONT_REGULAR,
    "Medium": FONT_MEDIUM,
    "Bold": FONT_BOLD,
}
# Each named text style takes its size, weight, and color from one role.
_TEXT_STYLE_ROLES = {
    "Window Title": "app_title",
    "Page Heading": "page",
    "Section Heading": "section",
    "Subsection Heading": "subsection",
    "Tab Label": "tab",
    "Body / Feature / Option / Value": "body",
    HELPER_TEXT_STYLE: "body",
}
_TEXT_ROLE_COLORS = {
    "app_title": TEXT_SECONDARY,
    "page": TEXT_SECONDARY,
    "section": TEXT_PRIMARY,
    "subsection": TEXT_PRIMARY,
    "tab": TEXT_PRIMARY,
    "body": TEXT_FIELD,
}


@dataclass(frozen=True)
class DesignValues:
    """Spacing and typography of the workflow window."""

    window_top_to_title: int = SPACE_WINDOW_TOP_TO_TITLE
    title_to_tabs: int = SPACE_TITLE_TO_TABS
    tabs_to_page_heading: int = SPACE_TABS_TO_PAGE_HEADING
    section_heading_to_child: int = SPACE_SECTION_HEADING_TO_CHILD
    subsection_heading_to_content: int = SPACE_SUBSECTION_HEADING_TO_CONTENT
    group_label_to_options: int = SPACE_GROUP_LABEL_TO_OPTIONS
    radio_option_to_option: int = SPACE_RADIO_OPTION_TO_OPTION
    control_to_control: int = SPACE_CONTROL_TO_CONTROL
    page_to_section: int = SPACE_PAGE_TO_SECTION
    subsection_to_subsection: int = SPACE_SUBSECTION_TO_SUBSECTION
    section_to_section: int = SPACE_SECTION_TO_SECTION
    viewport_to_following_section: int = SPACE_VIEWPORT_TO_FOLLOWING_SECTION
    section_column_gap: int = SPACE_SECTION_COLUMN_GAP
    compact_list_horizontal_inset: int = SPACE_COMPACT_LIST_HORIZONTAL_INSET
    compact_list_vertical_inset: int = SPACE_COMPACT_LIST_VERTICAL_INSET

    app_title_size: int = 22
    app_title_weight: str = "Medium"
    page_size: int = 20
    page_weight: str = "Bold"
    section_size: int = 16
    section_weight: str = "Bold"
    subsection_size: int = 14
    subsection_weight: str = "Medium"
    tab_size: int = 18
    tab_weight: str = "Medium"
    body_size: int = 14
    body_weight: str = "Regular"


DESIGN = DesignValues()


def font_for_weight(weight: str) -> str:
    """Resolve the requested NVIDIA Sans face."""
    return _FONT_PATHS.get(weight, FONT_REGULAR)


def text_style(style_name: str) -> dict:
    """Return the color, size, and font of a named text style."""
    role = _TEXT_STYLE_ROLES.get(style_name, "body")
    return {
        "color": _TEXT_ROLE_COLORS[role],
        "font_size": getattr(DESIGN, f"{role}_size"),
        "font": font_for_weight(getattr(DESIGN, f"{role}_weight")),
    }


FONT_BODY = 14

FIELD_STYLE = {
    "": {
        "background_color": BG_FIELD,
        "color": TEXT_SECONDARY,
        "font_size": FONT_BODY,
        "font": FONT_REGULAR,
        "border_radius": 2,
        "padding": SPACE_XXS,
    },
    ":disabled": {
        "background_color": BG_FIELD,
        "color": TEXT_MUTED,
        "font_size": FONT_BODY,
        "font": FONT_REGULAR,
        "border_radius": 2,
    },
}

BUTTON_STYLE = {
    "": {"background_color": BG_FIELD, "border_radius": 2, "padding": SPACE_XXS},
    ":hovered": {"background_color": BG_HOVER, "border_radius": 2},
    ":disabled": {"background_color": BG_DISABLED, "border_radius": 2},
    "Button.Label": {"color": TEXT_FIELD, "font_size": FONT_BODY, "font": FONT_REGULAR},
    "Button.Label:disabled": {"color": TEXT_DISABLED, "font_size": FONT_BODY, "font": FONT_REGULAR},
}
