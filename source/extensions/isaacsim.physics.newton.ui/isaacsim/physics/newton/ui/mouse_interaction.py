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

"""Viewport Shift + drag mouse picking for the Newton physics backend.

``omni.physx.ui`` forwards viewport Shift + drag gestures only to PhysX, so this module installs an
equivalent gesture that drives the registered Newton interaction provider while
Newton is the active simulation.
"""

from __future__ import annotations

from typing import Any

import carb
import carb.input
import carb.settings
import omni.appwindow
import omni.kit.app
import omni.timeline
import omni.ui as ui
from isaacsim.physics.newton import NewtonInteraction, acquire_interaction, get_active_physics_engine
from omni.kit.viewport.utility import get_active_viewport_window
from omni.ui import color as cl
from omni.ui import scene as sc

_FRAME_NAME = "isaacsim.physics.newton.ui.mouse_interaction_frame"
_NEWTON_ENGINE_NAME = "newton"
# Shared with omni.physx.ui so the same preference toggles mouse interaction for every backend.
_SETTING_MOUSE_INTERACTION_ENABLED = "/physics/mouseInteractionEnabled"

# Grab feedback matching omni.physx.ui's PhysicsInteractionManipulator.
_GRAB_LINE_THICKNESS = 2
_GRAB_TARGET_COLOR = cl("#90E110FF")
_GRAB_POINT_COLOR = cl("#FF2010FF")
_GRAB_CIRCLE_SIZE = 10
_GRAB_POINT_CIRCLE_SIZE = _GRAB_CIRCLE_SIZE + _GRAB_LINE_THICKNESS

_Point = tuple[float, float, float]


class _GrabManipulator(sc.Manipulator):
    """Draw a line from the grabbed point to the cursor target, with a circle on each end."""

    def __init__(self) -> None:
        super().__init__()
        self.points: tuple[_Point, _Point] | None = None

    def set_points(self, points: tuple[_Point, _Point] | None) -> None:
        """Update the drawn grab.

        Args:
            points: ``(target, grabbed)`` in stage units, or None to hide the feedback.
        """
        if points == self.points:
            return
        self.points = points
        self.invalidate()

    def on_build(self) -> None:
        """Rebuild the grab line and end circles."""
        if self.points is None:
            return
        target, grabbed = self.points
        sc.Line(target, grabbed, color=_GRAB_TARGET_COLOR, thickness=_GRAB_LINE_THICKNESS)
        with sc.Transform(transform=sc.Matrix44.get_translation_matrix(*target), look_at=sc.Transform.LookAt.CAMERA):
            with sc.Transform(scale_to=sc.Space.SCREEN):
                sc.Arc(_GRAB_CIRCLE_SIZE, color=_GRAB_TARGET_COLOR)
        with sc.Transform(transform=sc.Matrix44.get_translation_matrix(*grabbed)):
            with sc.Transform(look_at=sc.Transform.LookAt.CAMERA, scale_to=sc.Space.SCREEN):
                sc.Arc(_GRAB_POINT_CIRCLE_SIZE, color=_GRAB_POINT_COLOR, thickness=2, wireframe=True)


class _GestureAlwaysPass(sc.GestureManager):
    """Gesture manager that never blocks or gets blocked by other viewport gestures."""

    def can_be_prevented(self, gesture: sc.AbstractGesture) -> bool:
        """Never let another gesture prevent this one.

        Args:
            gesture: Gesture being evaluated.

        Returns:
            Always False.
        """
        return False

    def should_prevent(self, gesture: sc.AbstractGesture, preventer: sc.AbstractGesture) -> bool:
        """Never prevent another gesture.

        Args:
            gesture: Gesture being evaluated.
            preventer: Gesture that would prevent it.

        Returns:
            Always False.
        """
        return False


class NewtonMouseInteraction:
    """Forward viewport Shift + drag gestures to Newton mouse picking."""

    def __init__(self) -> None:
        self._scene_view: sc.SceneView | None = None
        self._viewport_api: Any = None
        self._input: carb.input.IInput | None = None
        self._keyboard: Any = None
        self._timeline_sub: Any = None
        self._update_sub: Any = None
        self._grab_manipulator: _GrabManipulator | None = None
        self._interaction: NewtonInteraction | None = None
        self._dragging = False

    def on_startup(self) -> None:
        """Install the viewport gesture, retrying on play if no viewport exists yet."""
        self._input = carb.input.acquire_input_interface()
        app_window = omni.appwindow.get_default_app_window()
        self._keyboard = app_window.get_keyboard() if app_window else None
        self._attach_scene_view()
        timeline_events = omni.timeline.get_timeline_interface().get_timeline_event_stream()
        self._timeline_sub = timeline_events.create_subscription_to_pop(self._on_timeline_event)

    def on_shutdown(self) -> None:
        """Release any active pick and remove the viewport gesture."""
        self._end_drag()
        self._timeline_sub = None
        if self._scene_view is not None and self._viewport_api is not None:
            self._scene_view.scene.clear()
            self._viewport_api.remove_scene_view(self._scene_view)
        self._scene_view = None
        self._grab_manipulator = None
        self._viewport_api = None
        self._keyboard = None
        self._input = None

    def _attach_scene_view(self) -> None:
        """Add a full-screen drag gesture to the active viewport."""
        if self._scene_view is not None:
            return
        viewport = get_active_viewport_window()
        if viewport is None:
            return
        with viewport.get_frame(_FRAME_NAME):
            with ui.ZStack():
                self._scene_view = sc.SceneView()
                with self._scene_view.scene:
                    sc.Screen(
                        gesture=sc.DragGesture(
                            manager=_GestureAlwaysPass(),
                            on_began_fn=self._on_drag_began,
                            on_changed_fn=self._on_drag_changed,
                            on_ended_fn=self._on_drag_ended,
                        )
                    )
                    self._grab_manipulator = _GrabManipulator()
        self._viewport_api = viewport.viewport_api
        self._viewport_api.add_scene_view(self._scene_view)

    def _on_timeline_event(self, event: carb.events.IEvent) -> None:
        """Attach late-created viewports on play and drop the pick when the simulation pauses or stops.

        Args:
            event: Timeline event.
        """
        if event.type == int(omni.timeline.TimelineEventType.PLAY):
            self._attach_scene_view()
        elif event.type in (
            int(omni.timeline.TimelineEventType.PAUSE),
            int(omni.timeline.TimelineEventType.STOP),
        ):
            self._end_drag()

    def _is_shift_pressed(self) -> bool:
        """Check whether either Shift key is held.

        Returns:
            True if a Shift key is pressed.
        """
        if self._input is None or self._keyboard is None:
            return False
        return bool(
            self._input.get_keyboard_value(self._keyboard, carb.input.KeyboardInput.LEFT_SHIFT)
            or self._input.get_keyboard_value(self._keyboard, carb.input.KeyboardInput.RIGHT_SHIFT)
        )

    def _should_pick(self) -> bool:
        """Check whether a new drag should start picking with Newton.

        Returns:
            True when Shift is held, the timeline plays, mouse interaction is enabled, and Newton is active.
        """
        return self._is_shift_pressed() and self._can_interact()

    def _can_interact(self) -> bool:
        """Check playback, preference, and engine selection throughout a drag.

        Returns:
            True while Newton mouse interaction is enabled.
        """
        if not omni.timeline.get_timeline_interface().is_playing():
            return False
        if not carb.settings.get_settings().get_as_bool(_SETTING_MOUSE_INTERACTION_ENABLED):
            return False
        return get_active_physics_engine().lower() == _NEWTON_ENGINE_NAME

    def _send_ray(self, sender: sc.DragGesture) -> bool:
        """Send the ray under the cursor to Newton with the input held.

        Args:
            sender: Drag gesture carrying the cursor position in NDC.

        Returns:
            True if the interaction provider accepted the ray.
        """
        origin, direction = self._scene_view.get_ray_from_ndc(sc.Vector2(*sender.gesture_payload.mouse))
        return self._interaction.handle_raycast(
            carb.Float3(origin[0], origin[1], origin[2]),
            carb.Float3(direction[0], direction[1], direction[2]),
            True,
        )

    def _end_drag(self) -> None:
        """Release the Newton pick and hide the grab feedback if a drag is in progress."""
        self._dragging = False
        self._update_sub = None
        if self._interaction is not None:
            self._interaction.cancel()
            self._interaction = None
        if self._grab_manipulator is not None:
            self._grab_manipulator.set_points(None)

    def _on_app_update(self, event: carb.events.IEvent) -> None:
        """Follow the simulated grab with the viewport feedback.

        Args:
            event: App update event.
        """
        if self._interaction is None or not self._interaction.has_input or not self._can_interact():
            self._end_drag()
            return
        if self._grab_manipulator is not None:
            self._grab_manipulator.set_points(self._interaction.get_pick_points())

    def _on_drag_began(self, sender: sc.DragGesture) -> None:
        """Start picking when a Shift + drag begins over the viewport.

        Args:
            sender: Drag gesture.
        """
        if not self._should_pick():
            return
        self._interaction = acquire_interaction()
        if self._interaction is None:
            return
        if not self._send_ray(sender):
            self._end_drag()
            return
        self._dragging = True
        self._update_sub = (
            omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self._on_app_update)
        )

    def _on_drag_changed(self, sender: sc.DragGesture) -> None:
        """Move the pick target with the cursor.

        Args:
            sender: Drag gesture.
        """
        if self._dragging:
            if not self._interaction.has_input or not self._can_interact() or not self._send_ray(sender):
                self._end_drag()

    def _on_drag_ended(self, sender: sc.DragGesture) -> None:
        """Release the pick when the drag ends.

        Args:
            sender: Drag gesture.
        """
        self._end_drag()
