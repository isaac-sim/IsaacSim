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

"""Kit extension: the per-step rope runtime.

Headless-safe: this extension has no required UI dependencies. The Create menu,
property panel and keyboard hotkeys live in the companion
``isaacsim.robot_setup.virtual_gantry.ui`` extension, which reaches the
manager published here via :func:`.._runtime.get_manager`.
"""

from __future__ import annotations

from typing import Any

import carb
import carb.eventdispatcher
import omni.ext
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

from ._runtime import VirtualGantryManager, _set_active_manager


class VirtualGantryExtension(omni.ext.IExt):
    """Separate inactive USD discovery from the admitted physics cohort."""

    def on_startup(self, ext_id: str) -> None:
        """Observe lifecycle boundaries and discover the current inactive stage.

        Args:
            ext_id: Extension identifier.
        """
        self._manager = VirtualGantryManager()
        self._physics_sub = None
        self._observers = []
        self._closing = False
        _set_active_manager(self._manager)
        dispatcher = carb.eventdispatcher.get_eventdispatcher()
        context = omni.usd.get_context()
        # PLAY precedes SimulationManager's warm-up physics step. Capturing here
        # ensures its USD writes cannot trigger our discovery listener. Kit's
        # forward_one_frame also emits PLAY -> tick -> PAUSE while paused.
        for event, callback, label in (
            (omni.timeline.GLOBAL_EVENT_PLAY, self._on_play, "play"),
            (omni.timeline.GLOBAL_EVENT_PAUSE, self._on_pause, "pause"),
            (omni.timeline.GLOBAL_EVENT_STOP, self._on_stop, "stop"),
            (context.stage_event_name(omni.usd.StageEventType.OPENED), self._on_opened, "opened"),
            (context.stage_event_name(omni.usd.StageEventType.CLOSING), self._on_closing, "closing"),
            (context.stage_event_name(omni.usd.StageEventType.CLOSED), self._on_closed, "closed"),
        ):
            self._observers.append(
                dispatcher.observe_event(
                    event_name=event,
                    on_event=callback,
                    observer_name=f"isaacsim.robot_setup.virtual_gantry.{label}",
                    order=-10000,
                )
            )
        for event in (SimulationEvent.SIMULATION_STARTED, SimulationEvent.SIMULATION_RESUMED):
            # Manager resets its callback registry on stage changes; lifecycle
            # observers must outlive those resets.
            self._observers.append(
                dispatcher.observe_event(
                    event_name=event.value,
                    on_event=self._on_ready,
                    observer_name=f"isaacsim.robot_setup.virtual_gantry.{event.name}",
                )
            )
        # Loading during playback stays dormant until an inactive boundary;
        # it must not discover candidates in an already active simulation.
        if not omni.timeline.get_timeline_interface().is_playing():
            self._manager.discover(context.get_stage())

    def on_shutdown(self) -> None:
        """Release owned callbacks and rendering without starting discovery."""
        self._closing = True
        self._unsubscribe_physics()
        self._observers.clear()
        _set_active_manager(None)
        self._manager.reset(clear_overlay=False)

    def _unsubscribe_physics(self) -> None:
        """Release the owned physics callback if one is registered."""
        if self._physics_sub is not None:
            SimulationManager.deregister_callback(self._physics_sub)
            self._physics_sub = None

    def _on_play(self, *_args: Any) -> None:
        """Capture eligible gantries and suspend discovery before physics starts.

        Args:
            *_args: Unused timeline event payload.
        """
        if not self._closing:
            self._manager.prepare(omni.usd.get_context().get_stage())

    def _on_ready(self, *_args: Any) -> None:
        """Start the prepared cohort and subscribe physics while ropes remain.

        Args:
            *_args: Unused simulation lifecycle event payload.
        """
        if self._closing or not self._manager._active:
            return
        if self._manager.start() and self._physics_sub is None:
            self._physics_sub = SimulationManager.register_callback(
                self._pre_step, event=SimulationEvent.PHYSICS_PRE_STEP
            )

    def _pre_step(self, step_dt: float, _context: Any = None) -> None:
        """Advance admitted ropes and release the callback when none remain.

        Args:
            step_dt: Physics timestep in seconds.
            _context: Unused physics step context.
        """
        try:
            if not self._manager.step(float(step_dt)):
                self._unsubscribe_physics()
        except Exception as exc:  # noqa: BLE001 — preserve the physics event bus.
            carb.log_warn(f"[virtual-gantry] Physics step failed: {exc!r}")
            self._unsubscribe_physics()

    def _on_pause(self, *_args: Any) -> None:
        """Suspend physics callbacks and resume discovery while paused.

        Args:
            *_args: Unused timeline event payload.
        """
        self._unsubscribe_physics()
        if not self._closing:
            self._manager.suspend(omni.usd.get_context().get_stage())

    def _on_stop(self, *_args: Any) -> None:
        """Release stopped ropes and resume discovery unless the stage is closing.

        Args:
            *_args: Unused timeline event payload.
        """
        self._unsubscribe_physics()
        context = omni.usd.get_context()
        if context.get_stage_state() == omni.usd.StageState.CLOSING:
            self._on_closing()
        elif not self._closing:
            self._manager.suspend(context.get_stage(), stopped=True)

    def _on_opened(self, *_args: Any) -> None:
        """Discover an opened stage when physics is inactive.

        Args:
            *_args: Unused stage event payload.
        """
        self._closing = False
        if not omni.timeline.get_timeline_interface().is_playing():
            self._manager.discover(omni.usd.get_context().get_stage())

    def _on_closing(self, *_args: Any) -> None:
        """Release runtime resources and suspend discovery for stage teardown.

        Args:
            *_args: Unused stage event payload.
        """
        self._closing = True
        self._unsubscribe_physics()
        # Skip discovery throughout stage teardown, including its implicit Stop.
        self._manager.reset(clear_overlay=False)

    def _on_closed(self, *_args: Any) -> None:
        """Ensure runtime resources remain released after the stage closes.

        Args:
            *_args: Unused stage event payload.
        """
        self._on_closing()
