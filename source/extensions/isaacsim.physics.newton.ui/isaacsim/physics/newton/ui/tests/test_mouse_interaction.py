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

"""Tests for forwarding viewport Shift + drag gestures to Newton mouse picking."""

from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import carb.settings
import omni.timeline
from omni.kit.test.async_unittest import AsyncTestCase

from .. import mouse_interaction
from ..mouse_interaction import NewtonMouseInteraction

_RAY_ORIGIN = (1.0, 2.0, 3.0)
_RAY_DIRECTION = (0.0, 0.0, -1.0)


class NewtonMouseInteractionTests(AsyncTestCase):
    """Validate when viewport drags start, move, and release Newton picks."""

    def setUp(self) -> None:
        """Create an interaction with a stubbed viewport ray and interaction provider."""
        self._settings = carb.settings.get_settings()
        self._saved_mouse_setting = self._settings.get(mouse_interaction._SETTING_MOUSE_INTERACTION_ENABLED)
        self._settings.set_bool(mouse_interaction._SETTING_MOUSE_INTERACTION_ENABLED, True)

        self.provider = MagicMock()
        self.provider.has_input = True
        self.provider.handle_raycast.return_value = True
        self.interaction = NewtonMouseInteraction()
        self.interaction._scene_view = MagicMock()
        self.interaction._scene_view.get_ray_from_ndc.return_value = (_RAY_ORIGIN, _RAY_DIRECTION)
        self.sender = SimpleNamespace(gesture_payload=SimpleNamespace(mouse=(0.1, -0.2)))

        self._patches = [
            patch.object(mouse_interaction, "acquire_interaction", return_value=self.provider),
            patch.object(mouse_interaction, "get_active_physics_engine", return_value="Newton"),
            patch.object(NewtonMouseInteraction, "_is_shift_pressed", return_value=True),
            patch.object(omni.timeline, "get_timeline_interface", return_value=MagicMock(is_playing=lambda: True)),
        ]
        self.mocks = [p.start() for p in self._patches]

    def tearDown(self) -> None:
        """Restore patched state."""
        self.interaction.on_shutdown()
        for p in reversed(self._patches):
            p.stop()
        if self._saved_mouse_setting is None:
            self._settings.destroy_item(mouse_interaction._SETTING_MOUSE_INTERACTION_ENABLED)
        else:
            self._settings.set(mouse_interaction._SETTING_MOUSE_INTERACTION_ENABLED, self._saved_mouse_setting)

    def _raycast_calls(self) -> list[tuple]:
        """Return the arguments of each forwarded raycast as plain tuples.

        Returns:
            One ``(origin, direction, has_input)`` tuple per call, with vectors as tuples or None.
        """
        calls = []
        for call in self.provider.handle_raycast.call_args_list:
            origin, direction, has_input = call.args
            to_tuple = lambda v: None if v is None else (v.x, v.y, v.z)  # noqa: E731
            calls.append((to_tuple(origin), to_tuple(direction), has_input))
        return calls

    def test_shift_drag_picks_moves_and_releases(self) -> None:
        """A Shift + drag sends rays and cancels the provider on release."""
        self.interaction._on_drag_began(self.sender)
        self.interaction._on_drag_changed(self.sender)
        self.interaction._on_drag_ended(self.sender)

        self.assertEqual(
            self._raycast_calls(),
            [
                (_RAY_ORIGIN, _RAY_DIRECTION, True),
                (_RAY_ORIGIN, _RAY_DIRECTION, True),
            ],
        )
        self.provider.cancel.assert_called_once()
        self.interaction._scene_view.get_ray_from_ndc.assert_called()

    def test_drag_ignored_without_shift(self) -> None:
        """A plain drag (camera or selection) never reaches Newton."""
        with patch.object(NewtonMouseInteraction, "_is_shift_pressed", return_value=False):
            self.interaction._on_drag_began(self.sender)
        self.interaction._on_drag_changed(self.sender)
        self.interaction._on_drag_ended(self.sender)
        self.provider.handle_raycast.assert_not_called()

    def test_drag_ignored_when_newton_inactive(self) -> None:
        """PhysX keeps handling Shift + drag when it is the active engine."""
        with patch.object(mouse_interaction, "get_active_physics_engine", return_value="PhysX"):
            self.interaction._on_drag_began(self.sender)
        self.interaction._on_drag_ended(self.sender)
        self.provider.handle_raycast.assert_not_called()

    def test_drag_ignored_when_stopped(self) -> None:
        """Picking requires the simulation to be playing."""
        with patch.object(omni.timeline, "get_timeline_interface", return_value=MagicMock(is_playing=lambda: False)):
            self.interaction._on_drag_began(self.sender)
        self.interaction._on_drag_ended(self.sender)
        self.provider.handle_raycast.assert_not_called()

    def test_drag_ignored_when_mouse_interaction_disabled(self) -> None:
        """The shared mouse interaction preference turns picking off."""
        self._settings.set_bool(mouse_interaction._SETTING_MOUSE_INTERACTION_ENABLED, False)
        self.interaction._on_drag_began(self.sender)
        self.interaction._on_drag_ended(self.sender)
        self.provider.handle_raycast.assert_not_called()

    def test_pause_releases_active_pick(self) -> None:
        """Pausing mid-drag drops the pick so the body is not pulled after resuming."""
        self.interaction._on_drag_began(self.sender)
        self.interaction._on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.PAUSE)))
        self.interaction._on_drag_changed(self.sender)
        self.interaction._on_drag_ended(self.sender)

        self.assertEqual(
            self._raycast_calls(),
            [(_RAY_ORIGIN, _RAY_DIRECTION, True)],
        )

    def test_backend_cancellation_ends_drag_without_restarting_pick(self) -> None:
        """A model reset or API cancellation cannot turn a drag update into a new press."""
        self.interaction._on_drag_began(self.sender)
        self.provider.has_input = False
        self.interaction._on_drag_changed(self.sender)
        self.assertFalse(self.interaction._dragging)
        self.provider.handle_raycast.assert_called_once()
        self.provider.cancel.assert_called_once()

    def test_disabled_interaction_cancels_stationary_drag(self) -> None:
        """Disabling interaction releases the pick even when the cursor is stationary."""
        self.interaction._on_drag_began(self.sender)
        self._settings.set_bool(mouse_interaction._SETTING_MOUSE_INTERACTION_ENABLED, False)
        self.interaction._on_app_update(None)
        self.assertFalse(self.interaction._dragging)
        self.provider.cancel.assert_called_once()

    def test_engine_switch_cancels_drag(self) -> None:
        """Moving after an engine switch cancels instead of sending another Newton ray."""
        self.interaction._on_drag_began(self.sender)
        with patch.object(mouse_interaction, "get_active_physics_engine", return_value="PhysX"):
            self.interaction._on_drag_changed(self.sender)
        self.provider.handle_raycast.assert_called_once()
        self.provider.cancel.assert_called_once()

    def test_release_uses_original_provider(self) -> None:
        """Replacing the runtime cannot cause a release to cancel another runtime's pick."""
        self.interaction._on_drag_began(self.sender)
        replacement = MagicMock()
        with patch.object(mouse_interaction, "acquire_interaction", return_value=replacement):
            self.interaction._on_drag_ended(self.sender)
        self.provider.cancel.assert_called_once()
        replacement.cancel.assert_not_called()

    def test_rejected_ray_does_not_start_drag(self) -> None:
        """An uninitialized runtime does not leave a UI input session or update subscription."""
        self.provider.handle_raycast.return_value = False
        self.interaction._on_drag_began(self.sender)
        self.assertFalse(self.interaction._dragging)
        self.assertIsNone(self.interaction._update_sub)

    def test_grab_feedback_follows_pick_and_clears_on_release(self) -> None:
        """While dragging, the viewport feedback tracks Newton's pick points; release hides it."""
        points = ((1.0, 0.0, 2.0), (0.5, 0.0, 2.0))
        self.provider.get_pick_points.return_value = points
        self.interaction._grab_manipulator = MagicMock()

        self.interaction._on_drag_began(self.sender)
        self.assertIsNotNone(self.interaction._update_sub, "Dragging should follow app updates")
        self.interaction._on_app_update(None)
        self.interaction._grab_manipulator.set_points.assert_called_with(points)

        self.interaction._on_drag_ended(self.sender)
        self.assertIsNone(self.interaction._update_sub, "Release should stop following app updates")
        self.interaction._grab_manipulator.set_points.assert_called_with(None)


class GrabManipulatorTests(AsyncTestCase):
    """Validate the grab feedback manipulator builds inside a scene view."""

    async def test_build_with_and_without_points(self) -> None:
        """Setting, changing, and clearing points rebuilds without errors."""
        import omni.kit.app
        from omni.ui import scene as sc

        from ..mouse_interaction import _GrabManipulator

        scene_view = sc.SceneView()
        with scene_view.scene:
            manipulator = _GrabManipulator()
        for points in (((1.0, 0.0, 2.0), (0.5, 0.0, 2.0)), ((1.5, 0.0, 2.0), (0.7, 0.0, 2.0)), None):
            manipulator.set_points(points)
            manipulator.on_build()
            await omni.kit.app.get_app().next_update_async()
            self.assertEqual(manipulator.points, points)
