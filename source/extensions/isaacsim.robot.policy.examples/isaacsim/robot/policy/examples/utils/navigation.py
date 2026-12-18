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

"""Goal navigation for velocity-command locomotion policies.

:class:`GoalNavigator` picks between ``mg.BaseController`` subclasses with an ``mg.SelectableController``,
plans around static footprints with :func:`plan_path`, and supervises progress with :class:`Watchdog`.
Nothing here touches the stage.
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Sequence
from dataclasses import dataclass
from enum import IntEnum

import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import warp as wp

__all__ = [
    "ConstantCommand",
    "Footprint",
    "GoalNavigator",
    "NavigationConfig",
    "NavigationMode",
    "Watchdog",
    "WatchdogEvent",
    "WaypointSteering",
    "plan_path",
]

Footprint = tuple[float, float, float, float]
"""Axis-aligned obstacle footprint ``(x_min, y_min, x_max, y_max)`` in meters."""

_SPEC = mg.RobotSpec(site_space=["base"])
_GOAL_MARGIN = 0.05  # extra goal clearance, so a free goal never rounds onto a blocked planning cell, m
_CELL = 0.05  # planning grid resolution, m


@dataclass(frozen=True)
class NavigationConfig:
    """Tuning of :class:`GoalNavigator`, its steering, and its watchdog."""

    clearance: float = 0.25  # distance kept from obstacle footprints, m
    max_speed: float = 0.25  # m/s
    max_yaw_rate: float = 0.8  # rad/s
    heading_gain: float = 1.5  # yaw rate per radian of bearing error, 1/s
    slowdown_distance: float = 0.3  # distance to the goal below which the speed tapers, m
    waypoint_radius: float = 0.2  # distance at which an intermediate waypoint counts as passed, m
    max_acceleration: tuple[float, float] = (0.5, 2.0)  # forward m/s^2 and yaw rad/s^2 slew limits
    arrive_radius: float = 0.15  # distance at which the robot holds at the goal, m
    leave_radius: float = 0.3  # distance from the goal that resumes navigation after holding, m
    back_off_speed: float = 0.15  # m/s
    back_off_time: float = 0.75  # s
    max_stalls: int = 3  # stalls toward one goal after which the robot is restarted
    fallen_up: float = 0.5  # base up-vector Z below which the robot counts as fallen
    upright_up: float = 0.85  # base up-vector Z the robot must hold to count as recovered
    upright_time: float = 0.5  # s
    restart_time: float = 4.0  # time fallen before a restart is requested, s
    stuck_time: float = 4.0  # window in which the remaining path must shrink by stuck_progress, s
    stuck_progress: float = 0.1  # minimum decrease of the remaining path length per stuck window, m


def _base_state(x: float, y: float, yaw: float) -> mg.RobotState:
    with wp.ScopedDevice("cpu"):
        return _SPEC.spatial_state(
            positions=wp.array([[x, y, 0.0]], dtype=wp.float32),
            orientations=wp.array([[math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]], dtype=wp.float32),
            as_robot_state=True,
        )


def _command_state(vx: float, wz: float) -> mg.RobotState:
    with wp.ScopedDevice("cpu"):
        return _SPEC.spatial_state(
            linear_velocities=wp.array([[vx, 0.0, 0.0]], dtype=wp.float32),
            angular_velocities=wp.array([[0.0, 0.0, wz]], dtype=wp.float32),
            as_robot_state=True,
        )


def _command(state: mg.RobotState) -> list[float]:
    linear = state.sites.linear_velocities.numpy()[0]
    angular = state.sites.angular_velocities.numpy()[0]
    return [float(linear[0]), float(linear[1]), float(angular[2])]


def _path_length(position: Sequence[float], waypoints: Sequence[Sequence[float]]) -> float:
    points = [tuple(position[:2]), *waypoints]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


class WaypointSteering(mg.BaseController):
    """Steer through planar waypoints.

    The forward speed follows the heading alignment and tapers near the goal; the yaw rate follows
    the bearing error. Both are slew limited so goal changes do not jerk the policy.

    Args:
        config: Speed, yaw-rate, and slew limits.
    """

    def __init__(self, config: NavigationConfig) -> None:
        self.config = config
        self.waypoints: list[tuple[float, float]] = []
        self._command = np.zeros(2)
        self._last_t = 0.0

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared ``base``-site interface."""
        return _SPEC

    def reset(self, *, t: float, **kwargs: object) -> bool:
        """Start the next command from rest."""
        self._command[:] = 0.0
        self._last_t = t
        return True

    def forward(self, *, estimated_state: mg.RobotState, t: float, **kwargs: object) -> mg.RobotState:
        """Return the body-frame command toward the next waypoint."""
        config = self.config
        x, y, _ = estimated_state.sites.positions.numpy()[0]
        w, _, _, z = estimated_state.sites.orientations.numpy()[0]
        while len(self.waypoints) > 1 and math.dist((x, y), self.waypoints[0]) < config.waypoint_radius:
            self.waypoints.pop(0)
        wx, wy = self.waypoints[0]
        bearing = math.remainder(math.atan2(wy - y, wx - x) - 2.0 * math.atan2(z, w), 2.0 * math.pi)
        taper = min(1.0, math.dist((x, y), self.waypoints[-1]) / config.slowdown_distance)
        speed = config.max_speed * max(0.0, math.cos(bearing)) ** 2 * taper
        yaw_rate = np.clip(config.heading_gain * bearing, -config.max_yaw_rate, config.max_yaw_rate)
        step = np.multiply(config.max_acceleration, max(0.0, t - self._last_t))
        self._last_t = t
        self._command += np.clip(np.array([speed, yaw_rate]) - self._command, -step, step)
        return _command_state(float(self._command[0]), float(self._command[1]))


class ConstantCommand(mg.BaseController):
    """Command a constant forward velocity: zero to hold still, negative to back off.

    Args:
        vx: Forward velocity in m/s.
    """

    def __init__(self, vx: float = 0.0) -> None:
        self._state = _command_state(vx, 0.0)

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared ``base``-site interface."""
        return _SPEC

    def reset(self, **kwargs: object) -> bool:
        """Nothing to reset."""
        return True

    def forward(self, **kwargs: object) -> mg.RobotState:
        """Return the constant command."""
        return self._state


def _contains(box: Footprint, point: Sequence[float]) -> bool:
    return box[0] <= point[0] <= box[2] and box[1] <= point[1] <= box[3]


def _crosses(a: Sequence[float], b: Sequence[float], box: Footprint) -> bool:
    """Return whether segment ``a``-``b`` touches the footprint ``box`` (slab test)."""
    t0, t1 = 0.0, 1.0
    for p, q, low, high in ((a[0], b[0], box[0], box[2]), (a[1], b[1], box[1], box[3])):
        if p == q:
            if not low <= p <= high:
                return False
            continue
        u, v = sorted(((low - p) / (q - p), (high - p) / (q - p)))
        t0, t1 = max(t0, u), min(t1, v)
    return t0 <= t1


def plan_path(
    start: Sequence[float],
    goal: Sequence[float],
    obstacles: Sequence[Footprint],
    bounds: Footprint,
    clearance: float = NavigationConfig.clearance,
) -> list[tuple[float, float]] | None:
    """Plan a planar path with 8-connected grid A* and line-of-sight shortcuts.

    Args:
        start: Start position ``(x, y)`` in meters.
        goal: Goal position ``(x, y)`` in meters.
        obstacles: Static obstacle footprints.
        bounds: Walkable region.
        clearance: Distance kept from the obstacle footprints, in meters.

    Returns:
        Waypoints from the first move to the goal, or ``None`` if the goal is unreachable, blocked, or out of bounds.
    """
    x0, y0, x1, y1 = bounds
    if not _contains(bounds, goal):
        return None
    nx, ny = int(math.ceil((x1 - x0) / _CELL)) + 1, int(math.ceil((y1 - y0) / _CELL)) + 1
    xs, ys = x0 + np.arange(nx) * _CELL, y0 + np.arange(ny) * _CELL

    blocked = np.zeros((nx, ny), dtype=bool)
    for ox0, oy0, ox1, oy1 in obstacles:
        blocked |= ((xs >= ox0 - clearance) & (xs <= ox1 + clearance))[:, None] & (
            (ys >= oy0 - clearance) & (ys <= oy1 + clearance)
        )[None, :]

    def to_cell(point: Sequence[float]) -> tuple[int, int]:
        return (
            int(np.clip(round((point[0] - x0) / _CELL), 0, nx - 1)),
            int(np.clip(round((point[1] - y0) / _CELL), 0, ny - 1)),
        )

    def free(a: tuple[int, int], b: tuple[int, int]) -> bool:
        steps = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
        for s in np.linspace(0.0, 1.0, steps + 1):
            if blocked[round(a[0] + (b[0] - a[0]) * s), round(a[1] + (b[1] - a[1]) * s)]:
                return False
        return True

    source, target = to_cell(start), to_cell(goal)
    escape = []
    if blocked[source]:
        # A robot inside the clearance band first walks straight to the nearest free cell whose segment crosses no
        # obstacle footprint; footprints that already contain the robot are ignored, so it can leave them.
        others = [box for box in obstacles if not _contains(box, start)]
        free_cells = np.argwhere(~blocked)
        points = np.stack([xs[free_cells[:, 0]], ys[free_cells[:, 1]]], axis=1)
        order = np.argsort(((points - np.asarray(start[:2])) ** 2).sum(axis=1))
        index = next((i for i in order if not any(_crosses(start, points[i], box) for box in others)), None)
        if index is None:
            return None
        source = (int(free_cells[index][0]), int(free_cells[index][1]))
        escape = [(float(points[index][0]), float(points[index][1]))]

    moves = [(dx, dy, math.hypot(dx, dy)) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    cost = {source: 0.0}
    frontier = [(0.0, source)]
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == target:
            break
        for dx, dy, length in moves:
            neighbor = (current[0] + dx, current[1] + dy)
            if not (0 <= neighbor[0] < nx and 0 <= neighbor[1] < ny) or blocked[neighbor]:
                continue
            new_cost = cost[current] + length
            if new_cost < cost.get(neighbor, math.inf):
                cost[neighbor] = new_cost
                came_from[neighbor] = current
                heuristic = math.hypot(target[0] - neighbor[0], target[1] - neighbor[1])
                heapq.heappush(frontier, (new_cost + heuristic, neighbor))
    if target not in cost:
        return None

    cells = [target]
    while cells[-1] != source:
        cells.append(came_from[cells[-1]])
    cells.reverse()
    shortcut = [cells[0]]
    index = 0
    while index < len(cells) - 1:
        reach = len(cells) - 1
        while reach > index + 1 and not free(cells[index], cells[reach]):
            reach -= 1
        shortcut.append(cells[reach])
        index = reach
    waypoints = [(float(xs[i]), float(ys[j])) for i, j in shortcut[1:-1]]
    return escape + waypoints + [(float(goal[0]), float(goal[1]))]


class WatchdogEvent(IntEnum):
    """Supervision outcome of one :meth:`Watchdog.update`."""

    OK = 0
    FALLEN = 1
    RECOVERED = 2
    STUCK = 3
    RESTART = 4


class Watchdog:
    """Detect falls and stalls from the base pose, in simulation time.

    Args:
        config: Fall, recovery, restart, and stall thresholds.
    """

    def __init__(self, config: NavigationConfig) -> None:
        self.config = config
        self.reset(0.0)

    def reset(self, t: float) -> None:
        """Forget fall and progress history at simulation time ``t``."""
        self._fallen_since: float | None = None
        self._upright_since: float | None = None
        self.mark_progress(t, math.inf)

    def mark_progress(self, t: float, distance: float) -> None:
        """Restart the progress window at time ``t`` with the remaining ``distance``, for example after a new plan."""
        self._window_start, self._best_distance = t, distance

    def update(self, t: float, up: float, distance: float | None) -> WatchdogEvent:
        """Classify the current pose.

        Args:
            t: Simulation time in seconds.
            up: World Z component of the base up vector.
            distance: Remaining path length in meters, or ``None`` when not navigating.
        """
        config = self.config
        if not math.isfinite(up):
            return WatchdogEvent.RESTART
        if self._fallen_since is not None:
            if up < config.upright_up:
                self._upright_since = None
            elif self._upright_since is None:
                self._upright_since = t
            elif t - self._upright_since >= config.upright_time:
                self.reset(t)
                return WatchdogEvent.RECOVERED
            return WatchdogEvent.RESTART if t - self._fallen_since >= config.restart_time else WatchdogEvent.OK
        if up < config.fallen_up:
            self._fallen_since = t
            return WatchdogEvent.FALLEN
        if distance is None:
            self.mark_progress(t, math.inf)
        elif distance < self._best_distance - config.stuck_progress:
            self.mark_progress(t, distance)
        elif t - self._window_start >= config.stuck_time:
            self.mark_progress(t, distance)
            return WatchdogEvent.STUCK
        return WatchdogEvent.OK


class NavigationMode(IntEnum):
    """Controller selection keys of :class:`GoalNavigator`."""

    NAVIGATE = 0
    HOLD = 1
    RECOVER = 2
    BACK_OFF = 3


class GoalNavigator:
    """Drive a velocity-command robot to planar goals around static obstacles.

    Call :meth:`update` once per policy step with the measured base pose.

    Args:
        obstacles: Static obstacle footprints.
        bounds: Walkable region; goals outside it are rejected.
        config: Tuning; defaults to :class:`NavigationConfig`.
    """

    def __init__(
        self, obstacles: Sequence[Footprint], bounds: Footprint, config: NavigationConfig | None = None
    ) -> None:
        self.obstacles = list(obstacles)
        self.bounds = bounds
        self.config = config or NavigationConfig()
        self.steering = WaypointSteering(self.config)
        self.watchdog = Watchdog(self.config)
        hold = ConstantCommand()
        self.controller = mg.SelectableController(
            {
                NavigationMode.NAVIGATE: self.steering,
                NavigationMode.HOLD: hold,
                NavigationMode.RECOVER: hold,
                NavigationMode.BACK_OFF: ConstantCommand(-self.config.back_off_speed),
            },
            NavigationMode.HOLD,
        )
        self.mode = NavigationMode.HOLD
        self.goal: tuple[float, float] | None = None
        self.restarts = 0
        self.notice = ""
        self._needs_plan = False
        self._back_off_until = 0.0
        self._stalls = 0

    def _is_free(self, point: Sequence[float]) -> bool:
        x, y = point[0], point[1]
        x0, y0, x1, y1 = self.bounds
        pad = self.config.clearance + _GOAL_MARGIN
        return (
            x0 <= x <= x1
            and y0 <= y <= y1
            and not any(
                ox0 - pad <= x <= ox1 + pad and oy0 - pad <= y <= oy1 + pad for ox0, oy0, ox1, oy1 in self.obstacles
            )
        )

    def set_goal(self, goal: Sequence[float] | None) -> bool:
        """Set the goal ``(x, y)`` in meters, or clear it with ``None`` to hold.

        A goal inside an obstacle or outside the bounds is rejected and clears the current goal.

        Returns:
            True if the goal was accepted.
        """
        accepted = goal is None or self._is_free(goal)
        self.notice, self._stalls = ("" if accepted else "Goal blocked or out of bounds"), 0
        self.goal = (float(goal[0]), float(goal[1])) if goal is not None and accepted else None
        self._needs_plan = self.goal is not None
        if self.goal is None:
            self.steering.waypoints = []
            if self.mode != NavigationMode.RECOVER:
                self.mode = NavigationMode.HOLD
        return accepted

    def reset(self, t: float = 0.0) -> None:
        """Hold, keeping the goal, and forget the supervision history at simulation time ``t``."""
        self.watchdog.reset(t)
        self.controller.reset(t=t)
        self.mode, self.steering.waypoints = NavigationMode.HOLD, []
        self._needs_plan, self._stalls = self.goal is not None, 0

    def update(self, t: float, position: Sequence[float], yaw: float, up: float) -> tuple[list[float], bool]:
        """Advance supervision and return the policy command.

        Args:
            t: Simulation time in seconds.
            position: Base position ``(x, y[, z])`` in meters.
            yaw: Base heading about world Z in radians.
            up: World Z component of the base up vector.

        Returns:
            The ``[vx, vy, wz]`` command and whether the robot must restart from its default state.
        """
        config = self.config
        x, y = float(position[0]), float(position[1])
        distance = math.dist(self.goal, (x, y)) if self.goal is not None else None
        remaining = _path_length((x, y), self.steering.waypoints) if self.mode == NavigationMode.NAVIGATE else None
        event = self.watchdog.update(t, up, remaining)
        if event == WatchdogEvent.STUCK:
            self._stalls += 1
            if self._stalls >= config.max_stalls:
                event = WatchdogEvent.RESTART
        if event == WatchdogEvent.RESTART:
            self.restarts += 1
            return [0.0, 0.0, 0.0], True
        if event == WatchdogEvent.FALLEN:
            self.mode = NavigationMode.RECOVER
        elif event == WatchdogEvent.STUCK:
            self.mode, self._back_off_until = NavigationMode.BACK_OFF, t + config.back_off_time
        elif event == WatchdogEvent.RECOVERED or (self.mode == NavigationMode.BACK_OFF and t >= self._back_off_until):
            self.mode, self._needs_plan = NavigationMode.HOLD, self.goal is not None

        if distance is not None and self.mode == NavigationMode.NAVIGATE and distance < config.arrive_radius:
            self.mode, self._needs_plan, self._stalls = NavigationMode.HOLD, False, 0
        elif distance is not None and self.mode == NavigationMode.HOLD:
            # Leave the hold to start a pending plan, or after drifting off the goal.
            self._needs_plan = distance > (config.arrive_radius if self._needs_plan else config.leave_radius)
            if self._needs_plan:
                self.mode = NavigationMode.NAVIGATE
        if self.mode == NavigationMode.NAVIGATE and self._needs_plan:
            self._needs_plan = False
            path = plan_path((x, y), self.goal, self.obstacles, self.bounds, config.clearance)
            if path is None:
                # Drop the goal instead of replanning on every tick; a new goal retries.
                self.goal, self.mode, self.notice = None, NavigationMode.HOLD, "No path"
            else:
                self.steering.waypoints = path
                self.watchdog.mark_progress(t, _path_length((x, y), path))
        self.controller.set_next_controller(self.mode)
        return _command(self.controller.forward(estimated_state=_base_state(x, y, yaw), t=t)), False
