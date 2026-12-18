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

"""MicroDuck goal-navigation sample: a velocity policy steered around props by a motion-generation navigator."""

from __future__ import annotations

import math
import time
from collections.abc import Callable

import carb.eventdispatcher
import isaacsim.core.experimental.utils.app as app_utils
import omni.kit.app
import omni.usd
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.policy.examples.interactive.example_base import PolicySampleBase
from isaacsim.robot.policy.examples.interactive.microduck.driver import NavigationDriver
from isaacsim.robot.policy.examples.interactive.microduck.scene import (
    GOAL_PATH,
    GOAL_PRESETS,
    OVERVIEW_EYE,
    OVERVIEW_TARGET,
    RIPPLE_PATH,
    build_scene,
    create_ripple,
    get_goal_marker_position,
    ring_points,
    set_goal_marker_position,
)
from isaacsim.robot.policy.examples.utils.navigation import NavigationMode
from isaacsim.storage.native import get_assets_root_path
from omni.kit.viewport.utility import get_active_viewport_window
from omni.ui import scene as sc
from pxr import Gf, UsdGeom

_GOAL_TOLERANCE = 0.05  # marker movement that counts as a new goal, m
_STATUS_INTERVAL = 25  # physics steps between status updates
_PULSE_PERIOD = 2.5  # seconds between goal ripples until the robot holds at the goal


class _NoPrevent(sc.GestureManager):
    """Let the click gesture run next to the viewport camera and selection gestures."""

    def can_be_prevented(self, gesture: sc.AbstractGesture) -> bool:
        return False


class MicroDuckNavigationExample(PolicySampleBase):
    """Walk the Pollen Robotics MicroDuck to a clicked goal on Newton.

    The bundled Isaac Lab velocity policy runs through :class:`RobotPolicyRunner`. A
    :class:`GoalNavigator` plans around the static props, picks the steering, hold, or recovery
    controller, and turns the goal into ``[vx, vy, yaw_rate]`` commands. The goal follows the
    ``/World/Goal`` marker; click the floor, move the marker, or pick a preset.
    """

    def __init__(self) -> None:
        super().__init__()
        self._world_settings["physics_dt"] = 0.005
        self._world_settings["rendering_dt"] = 0.02
        self._world_settings["device"] = "cuda"
        self._world_settings["backend"] = "torch"
        self.driver: NavigationDriver | None = None
        self.status_callback: Callable[[str], None] = lambda text: None
        self._prev_physics_engine: str | None = None
        self._steps = 0
        self._click_frame = None
        self._ripple_sub = None
        self._ripple_start, self._ripple_point, self._ripple_active = 0.0, (0.0, 0.0), False

    def setup_scene(self) -> None:
        """Switch to Newton and author the floor, props, goal marker, and robot."""
        self._snapshot_physics_state()
        self._prev_physics_engine = SimulationManager.get_active_physics_engine()
        if self._prev_physics_engine != "newton" and not SimulationManager.switch_physics_engine("newton"):
            raise RuntimeError("The MicroDuck navigation example needs the Newton physics engine.")
        SimulationManager.set_backend(self._world_settings["backend"])
        SimulationManager.set_physics_sim_device(self._world_settings["device"])

        assets_root_path = get_assets_root_path()
        if assets_root_path is None:
            raise RuntimeError("Could not find the Isaac Sim assets folder.")
        obstacles = build_scene(assets_root_path)
        self._ripple_root, self._ripple_parts = create_ripple(omni.usd.get_context().get_stage())
        self.driver = NavigationDriver(obstacles)
        self.driver.spawn()

    async def load_world_async(self) -> None:
        """Load the example; restore the previous physics state if loading fails or is cancelled."""
        try:
            await super().load_world_async()
        except BaseException:
            # The base sample registers its cleanup only after a successful load.
            self._physics_cleanup()
            raise

    async def setup_post_load(self) -> None:
        """Register the physics callback and click handler and frame the scene after it loads."""
        self._register_physics_callback()
        self._add_click_view()
        # The base load sets a default view after setup_scene, so set the overview here.
        ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=list(OVERVIEW_EYE), target=list(OVERVIEW_TARGET))

    def set_goal_preset(self, name: str) -> None:
        """Move the goal marker to a named preset; the robot picks it up on its next control tick.

        Args:
            name: Key of :data:`GOAL_PRESETS`.
        """
        set_goal_marker_position(omni.usd.get_context().get_stage(), GOAL_PRESETS[name])

    def restart_robot(self) -> None:
        """Respawn the robot at its start pose on the next physics step, keeping the goal."""
        self._physics_ready = False

    def status_text(self) -> str:
        """Describe the navigator state for the UI."""
        driver = self.driver
        if driver is not None and driver.failed:
            return "Policy failed: press Reset"
        if driver is None or driver.pose is None:
            return "Press Play to start"
        navigator = driver.navigator
        text = navigator.mode.name.replace("_", " ").title()
        if navigator.goal is not None:
            text += f" | {math.dist(navigator.goal, driver.pose.position[:2]):.2f} m to goal"
        text += f" | restarts {navigator.restarts}"
        return f"{text} | {navigator.notice}" if navigator.notice else text

    def on_physics_step(self, dt: float, context: object) -> None:
        """Follow the goal marker and advance the navigation driver.

        Args:
            dt: Time delta for the physics step.
            context: Physics step context information.
        """
        if not self._physics_ready:
            self.driver.restart()
            # Re-send the marker after every (re)start, so a dropped goal is retried.
            self._physics_ready, self._marker_seen = True, (math.inf, math.inf)
        marker = get_goal_marker_position(omni.usd.get_context().get_stage())
        if marker is not None and math.dist(marker, self._marker_seen) > _GOAL_TOLERANCE:
            self._marker_seen = marker
            self.driver.navigator.set_goal(marker)
        self.driver.step(dt)
        self._steps += 1
        if self._steps % _STATUS_INTERVAL == 0:
            self.status_callback(self.status_text())

    def _on_timeline_stop(self, event: object) -> None:
        super()._on_timeline_stop(event)
        # End the ripple on the next frame, so it does not author the stage while the stage stops or closes.
        self._ripple_start = -math.inf

    def physics_cleanup(self) -> None:
        """Release the runner and restore the physics engine and state captured in ``setup_scene``."""
        try:
            self._deregister_physics_callback()
            self._remove_click_view()
            if self.driver is not None:
                self.driver.close()
        finally:
            self.driver = None
            self._physics_ready = False
            if self._prev_physics_engine not in (None, SimulationManager.get_active_physics_engine()):
                SimulationManager.switch_physics_engine(self._prev_physics_engine)
            self._restore_physics_state()
            self._prev_physics_engine = None

    def _add_click_view(self) -> None:
        """Place the goal where the user clicks the floor; drags still orbit or select."""
        window = get_active_viewport_window()
        if window is None:
            return
        self._click_api, self._click_frame = window.viewport_api, window.get_frame("microduck.goal_click")
        with self._click_frame:
            view = sc.SceneView(child_windows_input=False)
            with view.scene:
                sc.Screen(gestures=[sc.ClickGesture(on_ended_fn=self._on_click, mouse_button=0, manager=_NoPrevent())])
        self._click_api.add_scene_view(view)
        for path in (f"{GOAL_PATH}/Ring", RIPPLE_PATH):
            omni.usd.get_context().set_pickable(path, False)
        self._ripple_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE, on_event=self._animate_ripple, observer_name="microduck.ripple"
        )

    def _remove_click_view(self) -> None:
        """Remove the click handler; the viewport holds the scene view only weakly."""
        self._ripple_sub = None
        if self._click_frame is not None:
            self._click_frame.clear()
        self._click_frame = None

    def _on_click(self, shape: sc.AbstractShape) -> None:
        # Intersect the camera ray through the click with the floor plane z = 0.
        x, y = shape.gesture_payload.mouse[:2]
        near, far = (self._click_api.ndc_to_world.Transform(Gf.Vec3d(x, y, z)) for z in (-1.0, 1.0))
        if near[2] > 0.0 > far[2]:
            point = near + (far - near) * (near[2] / (near[2] - far[2]))
            set_goal_marker_position(omni.usd.get_context().get_stage(), (point[0], point[1]))

    def _animate_ripple(self, _event: object) -> None:
        """Grow and fade the floor rings; repeat until the robot arrives."""
        t = time.monotonic() - self._ripple_start
        navigator = self.driver.navigator
        goal = navigator.goal
        moved = goal is not None and math.dist(goal, self._ripple_point) > _GOAL_TOLERANCE
        far = goal is not None and navigator.mode != NavigationMode.HOLD
        if app_utils.is_playing() and (moved or (t > _PULSE_PERIOD and far)):
            UsdGeom.XformCommonAPI(self._ripple_root).SetTranslate(Gf.Vec3d(goal[0], goal[1], 0.0))
            self._ripple_start, self._ripple_point, self._ripple_active = time.monotonic(), goal, True
            t = 0.0
        if not self._ripple_active:
            return
        self._ripple_active = t < 1.3
        for i, mesh, opacity, extra, height, alpha in self._ripple_parts:
            u = t - 0.14 * i
            if not 0.0 <= u < 1.0:
                mesh.MakeInvisible()
                continue
            mesh.MakeVisible()
            radius = 0.48 * (0.06 + 0.94 * (1.0 - (1.0 - u) ** 3))
            mesh.GetPointsAttr().Set(ring_points(radius, 0.018 - 0.009 * u + extra, height))
            opacity.Set(alpha * 0.78 * (1.0 - u) ** 1.6 * (1.0 - 0.15 * i))
