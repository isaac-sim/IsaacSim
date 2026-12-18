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

"""Independent, read-only checks for controller targets in the current stage."""

from __future__ import annotations

import carb.eventdispatcher
import omni.ui as ui
import omni.usd
from isaacsim.gui.components.ui_utils import get_style

from .stage_check_panel import StageCheckPanel

SETUP_WINDOW_NAME = "Teleop Setup"
_WINDOW_WIDTH = 760
_WINDOW_HEIGHT = 520


class TeleopSetupWindow(ui.Window):
    """Check current stage prims without acquiring a Teleop input session.

    Args:
        title: Workspace window title.
    """

    def __init__(self, title: str = SETUP_WINDOW_NAME) -> None:
        super().__init__(title, width=_WINDOW_WIDTH, height=_WINDOW_HEIGHT)
        self._destroyed = False
        self._stage_subscriptions = []
        self._stage_panel: StageCheckPanel | None = None
        try:
            with (
                self.frame,
                ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF),
                ui.VStack(height=0, spacing=8, style=get_style()),
            ):
                self._stage_panel = StageCheckPanel()
            context = omni.usd.get_context()
            self._stage_subscriptions = [
                carb.eventdispatcher.get_eventdispatcher().observe_event(
                    event_name=context.stage_event_name(event_type),
                    on_event=callback,
                    observer_name=f"teleop.stage_checks.{name}.{id(self)}",
                )
                for event_type, name, callback in (
                    (omni.usd.StageEventType.CLOSING, "closing", self._on_stage_closing),
                    (omni.usd.StageEventType.OPENED, "opened", self._on_stage_opened),
                )
            ]
        except BaseException:
            self.destroy()
            raise

    def destroy(self) -> None:
        """Release stage observers and widgets without changing the scene or session."""
        if self._destroyed:
            return
        self._destroyed = True
        if self._stage_panel is not None:
            self._stage_panel.destroy()
        self._stage_subscriptions = []
        super().destroy()

    def _on_stage_closing(self, _event: carb.eventdispatcher.Event) -> None:
        self._stage_panel.stage_closed()

    def _on_stage_opened(self, _event: carb.eventdispatcher.Event) -> None:
        self._stage_panel.stage_opened()
