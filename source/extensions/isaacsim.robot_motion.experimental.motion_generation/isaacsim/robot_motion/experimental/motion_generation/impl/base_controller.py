# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Base controller interface for robot motion generation in Isaac Sim."""

from abc import ABC, abstractmethod

from .types import RobotSpec, RobotState


class BaseController(ABC):
    """Interface class for controllers.

    Controllers implement reset and forward to produce desired robot states based on
    optional estimates and setpoints. Concrete controllers also expose a
    RobotSpec compatible with their states through the robot_spec property.
    Both state arguments may be None. Each controller decides which inputs it needs;
    missing required inputs cause forward() to return None and reset() to return False.
    State arguments default to None. All arguments are keyword-only, and t is required.
    """

    @property
    @abstractmethod
    def robot_spec(self) -> RobotSpec:
        """Return the interface shared by this controller and its states.

        Returns:
            The RobotSpec defining the controller's interface.

        Example:

            .. code-block:: python

                >>> from unittest.mock import Mock
                >>> from isaacsim.robot_motion.experimental import motion_generation as mg

                >>> spec = mg.RobotSpec(joint_space=["elbow"])
                >>> child = Mock(spec=mg.BaseController, robot_spec=spec)
                >>> controller = mg.SelectableController({0: child}, 0)
                >>> controller.robot_spec is spec
                True
        """

    @abstractmethod
    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Define the desired state of the robot at the next time-step.

        Args:
            estimated_state: Current estimated state, or None when not supplied.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controller.

        Returns:
            Desired robot state for the robot to track, or None if the controller cannot
            produce a valid output.

        Example:

        .. code-block:: python

            >>> controller = SomeController(robot_spec=spec)
            >>> desired = controller.forward(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t)
            >>> if desired is None:
            ...     print("Controller failed")
        """

    @abstractmethod
    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Reset the internal state of the controller to safe values.

        This should be called immediately before running the controller for the first time.
        This function is intended to bring the controller to a safe initial state.

        Args:
            estimated_state: Current estimated state, or None when not supplied.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controller.

        Returns:
            True if reset succeeded, False otherwise.

        Example:

        .. code-block:: python

            >>> controller = SomeController(robot_spec=spec)
            >>> if not controller.reset(estimated_state=estimated_state, setpoint_state=setpoint_state, t=t):
            ...     raise RuntimeError("Controller reset failed")
        """
