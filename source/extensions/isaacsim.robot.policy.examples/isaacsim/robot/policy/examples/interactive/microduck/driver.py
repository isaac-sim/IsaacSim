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

"""Physics-step driver that connects the goal navigator to the MicroDuck policy runner."""

from __future__ import annotations

import math
import shutil
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import carb
import numpy as np
from isaacsim.robot.policy.examples import RobotPolicyRunner
from isaacsim.robot.policy.examples.bundled.microduck import (
    _get_default_microduck_spec,
    disable_usd_actuators,
    get_microduck_spec,
)
from isaacsim.robot.policy.examples.interactive.microduck.scene import (
    ROBOT_PATH,
    SPAWN_POSITION,
    SPAWN_YAW,
    WALKABLE_BOUNDS,
)
from isaacsim.robot.policy.examples.utils.navigation import Footprint, GoalNavigator


@dataclass
class BasePose:
    """Planar summary of the robot base pose."""

    position: np.ndarray
    yaw: float
    up: float


class NavigationDriver:
    """Own the MicroDuck runner and its goal navigator, and advance both per physics step.

    Args:
        obstacles: Static obstacle footprints of the scene.
    """

    def __init__(self, obstacles: Sequence[Footprint]) -> None:
        spec = get_microduck_spec()
        self._export_folder = Path(spec.engines["newton"].model_path).parent
        self.runner = RobotPolicyRunner(
            spec,
            prim_path=ROBOT_PATH,
            position=list(SPAWN_POSITION),
            orientation=[math.cos(SPAWN_YAW / 2.0), 0.0, 0.0, math.sin(SPAWN_YAW / 2.0)],
        )
        self.navigator = GoalNavigator(obstacles, WALKABLE_BOUNDS)
        self.time = 0.0
        self.pose: BasePose | None = None
        """Base pose read at the last control tick, or ``None`` before the first one."""
        self._started = False
        self.failed = False
        """Whether the policy failed; the driver then waits for :meth:`restart`."""
        self._tick = 0

    def spawn(self) -> None:
        """Author the robot; the policy initializes on the first physics step."""
        self.runner.spawn()
        disable_usd_actuators(ROBOT_PATH)

    def restart(self) -> None:
        """Restart the robot from its spawn state on the next physics step, keeping the goal."""
        self._started = self.failed = False

    def base_pose(self) -> BasePose:
        """Read the robot base pose."""
        positions, orientations = self.runner.articulation.get_world_poses()
        position = positions.numpy().reshape(-1)[:3]
        w, x, y, z = orientations.numpy().reshape(-1)[:4]
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return BasePose(position, float(yaw), float(1.0 - 2.0 * (x * x + y * y)))

    def step(self, dt: float) -> None:
        """Advance navigation at the policy rate and the runner at the physics rate; never raises.

        Args:
            dt: Physics step in seconds.
        """
        if self.failed:
            return
        if not self.runner.articulation.is_physics_tensor_entity_valid():
            self._started = False
        try:
            self._step(dt)
        except Exception as error:  # noqa: BLE001 - a physics callback must not raise
            self.failed = True
            carb.log_error(f"MicroDuck navigation: policy deployment failed, stopping: {error}")

    def _step(self, dt: float) -> None:
        if not self._started:
            self._command = [0.0, 0.0, 0.0]
            self.runner.restart_from_default_state(self._command)
            self.navigator.reset(self.time)
            self._started = True
            # The restart ran the first runner step; count it so navigation runs on the policy's control ticks.
            self._tick = 1
            return
        self.time += dt
        if self._tick % self.runner.decimation == 0:
            pose = self.pose = self.base_pose()
            self._command, restart = self.navigator.update(self.time, pose.position, pose.yaw, pose.up)
            if restart:
                self._started = False
                return
        self._tick += 1
        self.runner.step(dt, self._command)

    def close(self) -> None:
        """Release the runner and remove the exported policy files."""
        self.runner.close()
        shutil.rmtree(self._export_folder, ignore_errors=True)
        _get_default_microduck_spec.cache_clear()
