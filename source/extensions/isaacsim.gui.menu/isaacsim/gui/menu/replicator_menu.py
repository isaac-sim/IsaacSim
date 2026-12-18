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

"""Compact controls for Kit's Replicator orchestrator."""

from __future__ import annotations

import asyncio
from functools import partial
from pathlib import Path
from typing import TYPE_CHECKING

import carb.events
import omni.kit.actions.core
import omni.kit.app
import omni.kit.menu.utils as menus
import omni.ui as ui
import omni.usd

if TYPE_CHECKING:
    from omni.replicator.core import orchestrator


class PlayControlsWindow(ui.Window):
    """Display transport buttons backed by Replicator's existing actions."""

    #: Window title used by the menu and workspace.
    TITLE: str = "Orchestrator Play Controls"
    #: Directory containing the transport icons.
    ICON_PATH: Path = Path(__file__).parents[3] / "data/play_controls"

    def __init__(self) -> None:
        from omni.replicator.core import orchestrator, utils

        self._orchestrator = orchestrator
        self._utils = utils
        super().__init__(self.TITLE, width=216, height=70)
        self._previewing = False
        registry = omni.kit.actions.core.get_action_registry()
        with self.frame:
            with ui.VStack(margin=4):
                with ui.HStack(
                    spacing=4,
                    height=36,
                    style={
                        "Button:checked": {"background_color": ui.color("#292929")},
                        "Button.Image": {"color": ui.color("#CCCCCC")},
                        "Button.Image:checked": {"color": ui.color("#6EC5F4")},
                        "Button.Image:pressed": {"color": ui.color("#6EC5F4")},
                        "Button.Image:disabled": {"color": ui.color("#666666")},
                    },
                ):
                    ui.Spacer()
                    self._back_button = ui.Button(
                        image_url=str(self.ICON_PATH / "prev.svg"),
                        image_width=26,
                        image_height=26,
                        width=36,
                        tooltip="Step back is not supported by the Replicator orchestrator",
                        enabled=False,
                    )
                    self._play_button = ui.Button(
                        image_url=str(self.ICON_PATH / "play.svg"),
                        image_width=26,
                        image_height=26,
                        width=36,
                        clicked_fn=self._toggle_play,
                    )
                    self._stop_button = ui.Button(
                        image_url=str(self.ICON_PATH / "stop.svg"),
                        image_width=26,
                        image_height=26,
                        width=36,
                        tooltip="Stop Replicator",
                        clicked_fn=partial(registry.execute_action, "omni.replicator.core", "stop"),
                    )
                    self._step_button = ui.Button(
                        image_url=str(self.ICON_PATH / "next.svg"),
                        image_width=26,
                        image_height=26,
                        width=36,
                        tooltip="Step forward once and pause",
                        clicked_fn=self._step,
                    )
                    ui.Spacer()
        self._status_callback = self._orchestrator.register_status_callback(self._update_status)
        self._update_status(self._orchestrator.get_status())
        self._update_subscription = (
            omni.kit.app.get_app()
            .get_update_event_stream()
            .create_subscription_to_pop(self._on_update, name="Replicator controls availability")
        )

    def _on_update(self, event: carb.events.IEvent) -> None:
        """Refresh controls when the Replicator graph appears or disappears."""
        if self._utils.get_replicator_graph_exists() != self._has_graph:
            self._update_status(self._orchestrator.get_status())

    def set_previewing(self, previewing: bool) -> None:
        """Prevent transport commands from overlapping a one-shot preview."""
        self._previewing = previewing
        self._update_status(self._orchestrator.get_status())

    def _toggle_play(self) -> None:
        """Pause playback, or start or resume an existing Replicator setup."""
        status = self._orchestrator.get_status()
        if status != self._orchestrator.Status.STARTED and not self._utils.get_replicator_graph_exists():
            return
        if status == self._orchestrator.Status.STARTED:
            action = "pause"
        elif status == self._orchestrator.Status.STOPPED:
            action = "start"
        else:
            action = "resume"
        omni.kit.actions.core.get_action_registry().execute_action("omni.replicator.core", action)

    def _step(self) -> None:
        """Pause if running, then request one Replicator step."""
        registry = omni.kit.actions.core.get_action_registry()
        if self._orchestrator.get_status() == self._orchestrator.Status.STARTED:
            registry.execute_action("omni.replicator.core", "pause")
        self._step_button.enabled = False
        registry.execute_action("omni.replicator.core", "step")

    def _update_status(self, status: orchestrator.Status) -> None:
        """Update button icons and availability for the orchestrator state."""
        self._has_graph = self._utils.get_replicator_graph_exists()
        ready = not self._previewing and omni.usd.get_context().get_stage() is not None
        idle = status in (
            self._orchestrator.Status.STOPPED,
            self._orchestrator.Status.PAUSED,
            self._orchestrator.Status.STEPPED,
        )
        playing = status == self._orchestrator.Status.STARTED
        paused = status in (self._orchestrator.Status.PAUSED, self._orchestrator.Status.STEPPED)
        # Show the action that clicking the button will perform.
        icon = "pause.svg" if playing else "play.svg"
        self._play_button.image_url = str(self.ICON_PATH / icon)
        self._play_button.checked = ready and (playing or paused)
        if not self._has_graph and not playing:
            self._play_button.tooltip = "Load a Replicator setup to play. Use the main toolbar for simulation."
        else:
            self._play_button.tooltip = "Pause Replicator" if playing else "Play / Resume Replicator"
        self._play_button.enabled = ready and (playing or (idle and self._has_graph))
        self._step_button.enabled = ready and (idle or playing)
        self._stop_button.checked = ready and status == self._orchestrator.Status.STOPPED
        self._stop_button.enabled = ready and status in (
            self._orchestrator.Status.STOPPED,
            self._orchestrator.Status.STARTED,
            self._orchestrator.Status.PAUSED,
            self._orchestrator.Status.STEPPED,
            self._orchestrator.Status.STEPPING,
        )
        self.frame.invalidate_raster()

    def destroy(self) -> None:
        """Release update and orchestrator callbacks when the window closes."""
        self._update_subscription = None
        if self._status_callback:
            self._status_callback.unregister()
            self._status_callback = None
        super().destroy()


class ReplicatorMenu(menus.MenuHelperExtensionFull):
    """Register Preview and the Play Controls window.

    Args:
        ext_id: Extension that owns the menu actions.
    """

    def __init__(self, ext_id: str) -> None:
        from omni.replicator.core import orchestrator

        self._orchestrator = orchestrator
        super().__init__()
        self._ext_id = ext_id
        self._preview_task = None
        self._shutting_down = False
        self.menu_startup(self._create_window, PlayControlsWindow.TITLE, "Play Controls", "Tools/Replicator")
        omni.kit.actions.core.get_action_registry().register_action(ext_id, "preview_replicator", self._preview)
        self._preview_items = [
            menus.MenuItemDescription(
                name="Replicator",
                sub_menu=[
                    menus.MenuItemDescription(
                        name="Preview",
                        onclick_action=(ext_id, "preview_replicator"),
                        radio_group="replicator_preview",
                        ticked_fn=self._is_previewing,
                        enable_fn=lambda: self._orchestrator.get_status() == self._orchestrator.Status.STOPPED
                        and not self._is_previewing(),
                    )
                ],
            )
        ]
        menus.add_menu_items(self._preview_items, "Tools")
        self._status_callback = self._orchestrator.register_status_callback(
            lambda status: menus.refresh_menu_items("Tools")
        )
        self._stage_callback = (
            omni.usd.get_context()
            .get_stage_event_stream()
            .create_subscription_to_pop(self._on_stage_event, order=1000, name="Replicator play controls")
        )

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        """Refresh control availability when a stage opens or closes."""
        if event.type not in (int(omni.usd.StageEventType.OPENED), int(omni.usd.StageEventType.CLOSED)):
            return
        if self._window:
            self._window.set_previewing(self._is_previewing())
        menus.refresh_menu_items("Tools")

    def _is_previewing(self) -> bool:
        """Return whether a preview is still running."""
        return self._preview_task is not None and not self._preview_task.done()

    def _create_window(self) -> PlayControlsWindow:
        """Create controls that reflect the current preview state."""
        window = PlayControlsWindow()
        window.set_previewing(self._is_previewing())
        return window

    def _preview(self) -> None:
        """Start one preview if the orchestrator is stopped and idle."""
        if self._is_previewing() or self._orchestrator.get_status() != self._orchestrator.Status.STOPPED:
            return
        self._preview_task = asyncio.ensure_future(self._preview_async())
        if self._window:
            self._window.set_previewing(True)
        menus.refresh_menu_items("Tools")

    async def _preview_async(self) -> None:
        """Run a preview and restore the controls when it finishes."""
        try:
            await self._orchestrator.preview_async()
        finally:
            self._preview_task = None
            if not self._shutting_down:
                if self._window:
                    self._window.set_previewing(False)
                menus.refresh_menu_items("Tools")

    def shutdown(self) -> None:
        """Release the window, menu entries, actions, and subscriptions."""
        self._shutting_down = True
        self._stage_callback = None
        if self._preview_task:
            self._preview_task.cancel()
        self._status_callback.unregister()
        self._status_callback = None
        menus.remove_menu_items(self._preview_items, "Tools")
        omni.kit.actions.core.get_action_registry().deregister_action(self._ext_id, "preview_replicator")
        self.menu_shutdown()
