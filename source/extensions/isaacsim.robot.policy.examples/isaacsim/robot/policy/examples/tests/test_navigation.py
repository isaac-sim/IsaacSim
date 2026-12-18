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

"""Engine-neutral tests for the goal navigator used by the MicroDuck example."""

import math
from collections.abc import Sequence

import omni.kit.test
from isaacsim.robot.policy.examples.utils.navigation import (
    Footprint,
    GoalNavigator,
    NavigationConfig,
    NavigationMode,
    Watchdog,
    WatchdogEvent,
    plan_path,
)

BOUNDS = (-2.2, -2.2, 2.2, 2.2)
WALL = [(-0.65, 0.1, 0.57, 0.5)]


def _inside(point: Sequence[float], box: Footprint, pad: float = 0.0) -> bool:
    return box[0] - pad <= point[0] <= box[2] + pad and box[1] - pad <= point[1] <= box[3] + pad


def _run(
    navigator: GoalNavigator, position: tuple[float, float], up: float, seconds: float
) -> tuple[set[NavigationMode], bool, float]:
    """Hold the robot still until it restarts or ``seconds`` pass; return the modes seen, the restart, and the time."""
    t, modes, restarted = 0.0, set(), False
    while t < seconds and not restarted:
        _, restarted = navigator.update(t, position, 0.0, up)
        modes.add(navigator.mode)
        t += 0.02
    return modes, restarted, t


class TestNavigation(omni.kit.test.AsyncTestCase):
    """Test path planning, supervision, and controller selection without physics."""

    async def test_plan_detours_around_obstacle(self) -> None:
        """The planned path ends at the goal and keeps its clearance from the wall."""
        path = plan_path((0.0, -1.0), (0.0, 1.1), WALL, BOUNDS)
        self.assertIsNotNone(path)
        self.assertEqual(path[-1], (0.0, 1.1))
        for point in path:
            self.assertFalse(_inside(point, WALL[0], pad=0.2), f"waypoint {point} is too close to the wall")

    async def test_plan_rejects_blocked_goal(self) -> None:
        """A goal inside an obstacle has no path, and the navigator rejects it with a notice."""
        self.assertIsNone(plan_path((0.0, -1.0), (0.0, 0.3), WALL, BOUNDS))
        navigator = GoalNavigator(WALL, BOUNDS)
        self.assertFalse(navigator.set_goal((0.0, 0.3)))
        self.assertEqual(navigator.notice, "Goal blocked or out of bounds")
        self.assertIsNone(navigator.goal)

    async def test_unicycle_reaches_goal_and_holds(self) -> None:
        """An ideal unicycle following the commands reaches the goal without entering the wall, then stands still."""
        navigator = GoalNavigator(WALL, BOUNDS)
        self.assertTrue(navigator.set_goal((0.0, 1.1)))
        x, y, yaw, t, dt = 0.0, -1.0, 0.0, 0.0, 0.02
        for _ in range(int(40.0 / dt)):
            command, restart = navigator.update(t, (x, y), yaw, 1.0)
            self.assertFalse(restart)
            yaw += command[2] * dt
            x += command[0] * math.cos(yaw) * dt
            y += command[0] * math.sin(yaw) * dt
            t += dt
            self.assertFalse(_inside((x, y), WALL[0]), f"robot entered the wall at ({x:.2f}, {y:.2f})")
            if (
                navigator.mode == NavigationMode.HOLD
                and math.dist((x, y), navigator.goal) < navigator.config.arrive_radius
            ):
                break
        self.assertLess(math.dist((x, y), (0.0, 1.1)), navigator.config.arrive_radius)
        for _ in range(50):
            command, _ = navigator.update(t, (x, y), yaw, 1.0)
            t += dt
        self.assertEqual(command, [0.0, 0.0, 0.0])

    async def test_fall_triggers_recovery_then_restart(self) -> None:
        """A fallen robot is held in recovery, then restarted after the restart timeout."""
        navigator = GoalNavigator(WALL, BOUNDS)
        navigator.set_goal((1.0, -1.0))
        modes, restarted, t = _run(navigator, (0.0, -1.0), 0.0, 10.0)
        self.assertIn(NavigationMode.RECOVER, modes)
        self.assertTrue(restarted)
        self.assertEqual(navigator.restarts, 1)
        self.assertLess(t, navigator.config.restart_time + 1.0)

    async def test_watchdog_detects_no_progress(self) -> None:
        """The watchdog reports a stuck robot when the goal distance stops shrinking."""
        config = NavigationConfig()
        watchdog = Watchdog(config)
        self.assertEqual(watchdog.update(0.0, 1.0, 2.0), WatchdogEvent.OK)
        self.assertEqual(watchdog.update(config.stuck_time + 0.1, 1.0, 2.0), WatchdogEvent.STUCK)
        self.assertEqual(Watchdog(config).update(0.0, math.nan, None), WatchdogEvent.RESTART)

    async def test_plan_leaves_clearance_band(self) -> None:
        """A start inside the clearance band escapes along the corridor without crossing a wall."""
        walls = [(-0.32, -1.0, -0.22, 1.0), (0.28, -1.0, 0.38, 1.0)]
        path = plan_path((0.12, 0.0), (1.5, 0.0), walls, BOUNDS)
        self.assertIsNotNone(path)
        self.assertEqual(path[-1], (1.5, 0.0))
        self.assertTrue(-0.22 < path[0][0] < 0.28, f"escape {path[0]} crosses a wall")

    async def test_escape_never_crosses_a_wall(self) -> None:
        """Escape segments from starts near cell boundaries stay between the walls."""
        walls = [(-0.05, -1.0, 0.0, 1.0), (0.30, -1.0, 0.35, 1.0)]
        for x in (0.01, 0.02, 0.025, 0.1, 0.27, 0.29):
            path = plan_path((x, 0.0), (1.5, 0.0), walls, BOUNDS)
            self.assertIsNotNone(path)
            for s in (k / 100 for k in range(101)):
                point = (x + (path[0][0] - x) * s, path[0][1] * s)
                self.assertFalse(any(_inside(point, wall) for wall in walls), f"escape {path[0]} from x={x} crosses")

    async def test_plan_rejects_goal_out_of_bounds(self) -> None:
        """A goal outside the walkable bounds has no path."""
        self.assertIsNone(plan_path((0.0, 0.0), (3.0, 0.0), [], (-1.0, -1.0, 1.0, 1.0)))

    async def test_enclosed_goal_is_dropped(self) -> None:
        """A free but unreachable goal is dropped once, with a notice, instead of replanned every tick."""
        pen = [(1.0, 1.0, 2.0, 1.1), (1.0, 1.9, 2.0, 2.0), (1.0, 1.0, 1.1, 2.0), (1.9, 1.0, 2.0, 2.0)]
        navigator = GoalNavigator(pen, BOUNDS)
        self.assertTrue(navigator.set_goal((1.5, 1.5)))
        command, restart = navigator.update(0.0, (-1.0, -1.0), 0.0, 1.0)
        self.assertFalse(restart)
        self.assertEqual(command, [0.0, 0.0, 0.0])
        self.assertEqual(navigator.notice, "No path")
        self.assertIsNone(navigator.goal)
        self.assertEqual(navigator.mode, NavigationMode.HOLD)

    async def test_repeated_stalls_restart(self) -> None:
        """A robot that never moves backs off on each stall, then restarts after three stalls."""
        navigator = GoalNavigator(WALL, BOUNDS)
        self.assertTrue(navigator.set_goal((1.5, -1.0)))
        modes, restarted, _ = _run(navigator, (-1.0, -1.0), 1.0, 60.0)
        self.assertIn(NavigationMode.BACK_OFF, modes)
        self.assertTrue(restarted)
        self.assertEqual(navigator.restarts, 1)

    async def test_fall_recovers_then_resumes(self) -> None:
        """A robot that stands up again holds, then resumes navigation; clearing the goal holds it still."""
        navigator = GoalNavigator(WALL, BOUNDS)
        self.assertTrue(navigator.set_goal((1.0, -1.0)))
        navigator.update(0.0, (0.0, -1.0), 0.0, 0.0)
        self.assertEqual(navigator.mode, NavigationMode.RECOVER)
        t = 0.0
        while navigator.mode == NavigationMode.RECOVER and t < 2.0:
            t += 0.02
            navigator.update(t, (0.0, -1.0), 0.0, 1.0)
        self.assertEqual(navigator.mode, NavigationMode.NAVIGATE)
        self.assertTrue(navigator.set_goal(None))
        command, _ = navigator.update(t + 0.02, (0.0, -1.0), 0.0, 1.0)
        self.assertEqual((navigator.mode, command), (NavigationMode.HOLD, [0.0, 0.0, 0.0]))

    async def test_clearing_goal_stops_back_off(self) -> None:
        """Clearing the goal while backing off holds the robot still."""
        navigator = GoalNavigator(WALL, BOUNDS)
        self.assertTrue(navigator.set_goal((1.5, -1.0)))
        t = 0.0
        while navigator.mode != NavigationMode.BACK_OFF and t < 10.0:
            navigator.update(t, (-1.0, -1.0), 0.0, 1.0)
            t += 0.02
        self.assertEqual(navigator.mode, NavigationMode.BACK_OFF)
        navigator.set_goal(None)
        command, _ = navigator.update(t, (-1.0, -1.0), 0.0, 1.0)
        self.assertEqual((navigator.mode, command), (NavigationMode.HOLD, [0.0, 0.0, 0.0]))
