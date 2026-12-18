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

"""Optional owned viewport drawing; imported only when an enabled rope draws."""

from __future__ import annotations

from typing import Any


class _DrawingHost:
    """One reusable frame and scene view per viewport, shared by owned ropes.

    Args:
        window: Viewport window that owns the overlay frame.
        scene: Scene module used to create the owned scene view.
    """

    def __init__(self, window: Any, scene: Any) -> None:
        self.window = window
        self.frame = window.get_frame("isaacsim.robot_setup.virtual_gantry")
        self.count = 0
        with self.frame:
            self.view = scene.SceneView()
        window.viewport_api.add_scene_view(self.view)


_HOSTS: dict[int, _DrawingHost] = {}


class GantryDrawing:
    """A rope line and anchor marker in an owned scene group.

    No USD prims or update subscriptions are created. Ropes share one bounded
    viewport frame, released when its last owned drawing is removed.
    """

    @classmethod
    def create(cls) -> GantryDrawing | None:
        """Create an owned overlay in the active viewport.

        Returns:
            The owned drawing, or None when no active viewport is available.
        """
        from omni.kit.viewport.utility import get_active_viewport_window
        from omni.ui import scene as sc

        window = get_active_viewport_window()
        if window is None:
            return None
        host = _HOSTS.get(id(window))
        if host is None:
            host = _DrawingHost(window, sc)
            _HOSTS[id(window)] = host
        drawing = cls()
        drawing._host = host
        with host.view.scene:
            drawing._group = sc.Transform()
            with drawing._group:
                drawing._line = sc.Line([0, 0, 0], [0, 0, 0], thickness=2)
                drawing._point = sc.Points([[0, 0, 0]], colors=[0xFF0000FF], sizes=[12])
        host.count += 1
        return drawing

    def update(self, anchor: Any, attach: Any, taut: bool) -> None:
        """Update this overlay's geometry without touching other scene groups.

        Args:
            anchor: World anchor position.
            attach: World attach position.
            taut: Whether the rope carries load.
        """
        self._line.start = list(anchor)
        self._line.end = list(attach)
        self._line.color = 0xFF33F21A if taut else 0xFF999999
        self._point.positions = [list(anchor)]

    def destroy(self, clear_scene: bool = True) -> None:
        """Detach owned UI objects without accessing the stage or renderer.

        Args:
            clear_scene: Whether to clear shapes explicitly before detaching.
                False is appropriate during stage or extension teardown.
        """
        host = self._host
        if host is None:
            return
        self._host = None
        if clear_scene:
            self._group.clear()
        self._group.destroy()
        self._group = self._line = self._point = None
        host.count -= 1
        if host.count == 0:
            _HOSTS.pop(id(host.window), None)
            host.window.viewport_api.remove_scene_view(host.view)
            # The viewport retains named frames. Reuse one stable name, and
            # remove its UI children so no SceneView remains registered or drawn.
            host.frame.clear()
            host.view = host.window = host.frame = None
