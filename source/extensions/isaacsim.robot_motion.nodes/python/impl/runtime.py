# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Implement the Kit adapter's controller lifecycle and articulation output conversion."""

from __future__ import annotations

import math

import numpy as np
from isaacsim.robot_motion.experimental.motion_generation import BaseController, RobotState
from isaacsim.robot_motion.nodes.impl.objects import claim_controller, release_controller


class ControllerRunner:
    """Own execution history for one controller runtime instance."""

    def __init__(self) -> None:
        self.controller: BaseController | None = None
        self.initialized = False
        self.last_time: float | None = None
        self.reset_high = False

    def close(self) -> None:
        """Release controller ownership and discard execution history."""
        if self.controller is not None:
            release_controller(self.controller, self)
        self.controller = None
        self.initialized = False
        self.last_time = None
        self.reset_high = False

    def step(
        self,
        controller: BaseController,
        estimated: RobotState | None,
        setpoint: RobotState | None,
        time: float,
        reset: bool = False,
        arguments: dict | None = None,
    ) -> RobotState | None:
        """Reset as necessary and advance a controller once.

        Args:
            controller: Controller to execute exclusively through this runner.
            estimated: Optional current measured state.
            setpoint: Optional desired setpoint.
            time: Current simulation time.
            reset: Reset request, acted on at its rising edge.
            arguments: Optional controller-specific keyword arguments.

        Returns:
            Complete desired state, or None when reset or forward produces no output.
        """
        if not isinstance(controller, BaseController) or not math.isfinite(time):
            raise ValueError("Expected a BaseController and finite simulation time.")
        for state in (estimated, setpoint):
            if state is not None and (not isinstance(state, RobotState) or state.robot_spec != controller.robot_spec):
                raise ValueError("Controller and input states must share the same RobotSpec.")
        arguments = {} if arguments is None else dict(arguments)
        if {"estimated_state", "setpoint_state", "t"} & arguments.keys():
            raise ValueError("Controller arguments cannot override the dedicated state and time inputs.")
        if controller is not self.controller:
            self.close()
            claim_controller(controller, self)
            self.controller = controller
        if (reset and not self.reset_high) or (self.last_time is not None and time < self.last_time):
            self.initialized = False
        self.reset_high = reset
        self.last_time = time
        kwargs = dict(estimated_state=estimated, setpoint_state=setpoint, t=time, **arguments)
        try:
            if not self.initialized:
                self.initialized = bool(controller.reset(**kwargs))
                if not self.initialized:
                    return None
            desired = controller.forward(**kwargs)
            if desired is not None and (
                not isinstance(desired, RobotState) or desired.robot_spec != controller.robot_spec
            ):
                raise ValueError("Controller output must be a RobotState with the shared RobotSpec, or None.")
            return desired
        except Exception:
            self.initialized = False
            raise


def joint_commands(state: RobotState) -> tuple[list[str], np.ndarray, np.ndarray, np.ndarray]:
    """Convert sparse joint quantities to arrays accepted by Articulation Controller.

    Args:
        state: Desired robot state.

    Returns:
        Complete ordered joint names and position, velocity, and effort commands.
        Absent quantities are empty; absent entries in a present quantity are NaN.

    Raises:
        ValueError: If a commanded entry is nonfinite.
    """
    commands = [np.empty(0, dtype=np.float64) for _ in range(3)]
    if state.joints is not None:
        values = state.joints.data_array.numpy()
        valid = state.joints.valid_array.numpy()
        if not np.isfinite(values[valid]).all():
            raise ValueError("Commanded joint values must be finite.")
        for row in range(3):
            if valid[row].any():
                commands[row] = np.where(valid[row], values[row], np.nan).astype(np.float64)
    return state.robot_spec.joint_space, *commands
