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

"""Reusable OmniUI layout containers for the MobilityGen user interface."""

from contextlib import contextmanager
from typing import Iterator

import omni.ui as ui

from .style import PANEL_PADDING, PANEL_RADIUS, PANEL_ROW_SPACING, PARAMETER_PANEL_BG

_TRANSPARENT = 0x00000000

# The panel background is drawn by a rectangle behind the content, so the stacks that lay the
# content out must not paint over it with the stylesheet's default background color.
_PANEL_CONTENT_STYLE = {
    "Frame": {"background_color": _TRANSPARENT},
    "HStack": {"background_color": _TRANSPARENT},
    "VStack": {"background_color": _TRANSPARENT},
}


@contextmanager
def parameter_panel() -> Iterator[None]:
    """Build a rounded panel that groups parameter rows, and enter its content stack.

    Widgets created inside the ``with`` block are stacked vertically, evenly spaced, and
    inset from the panel edges.

    Yields:
        ``None``. The panel is entered as a side effect, like any other OmniUI container.
    """
    with ui.ZStack(height=0):
        ui.Rectangle(style={"background_color": PARAMETER_PANEL_BG, "border_radius": PANEL_RADIUS})
        with ui.VStack(height=0, spacing=0, style=_PANEL_CONTENT_STYLE):
            ui.Spacer(height=PANEL_PADDING)
            with ui.HStack(height=0, spacing=0):
                ui.Spacer(width=PANEL_PADDING)
                with ui.VStack(height=0, spacing=PANEL_ROW_SPACING):
                    yield
                ui.Spacer(width=PANEL_PADDING)
            ui.Spacer(height=PANEL_PADDING)
