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

"""Implementation for robot motion trajectory following controllers."""

import warp as wp
from isaacsim.common.profiling import ovpc

from ._logging import log
from .base_controller import BaseController
from .trajectory import Trajectory
from .types import RobotSpec, RobotState, SignalKey, check_robot_state_specs, combine_robot_states


class TrajectoryFollower(BaseController):
    """Controller implementation to follow a generic trajectory.

    The controller requires a trajectory to be set via `set_trajectory()` before calling
    `reset()`. Before any trajectory has been supplied, `reset()` returns False and
    `forward()` returns None.

    While following a trajectory, forward() returns target commands and a completion
    signal set to False. After the trajectory ends, every forward() call returns a
    RobotState containing only the completion signal set to True, with no joint or
    site commands. Setting a new trajectory clears completion. None indicates an error.

    Args:
        robot_spec: Shared robot interface used by the trajectory and controller states.
        completion_signal: Scalar boolean signal declared in robot_spec, reserved for completion status.

    Raises:
        ValueError: If robot_spec is invalid or completion_signal is not a declared scalar boolean signal.

    Example:

        .. code-block:: python

            >>> completed = SignalKey("trajectory_completed", wp.bool)
            >>> spec = RobotSpec(joint_space=["joint_0"], signals=[completed])
            >>> follower = TrajectoryFollower(robot_spec=spec, completion_signal=completed)
    """

    def __init__(self, robot_spec: RobotSpec, *, completion_signal: SignalKey) -> None:
        self._robot_spec: RobotSpec = robot_spec
        if not isinstance(self._robot_spec, RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        if (
            not isinstance(completion_signal, SignalKey)
            or completion_signal.dtype is not wp.bool
            or completion_signal.shape != ()
            or robot_spec.signals.get(completion_signal.name) != completion_signal
        ):
            raise ValueError("completion_signal must be a scalar boolean signal declared in robot_spec.")
        self._completed = False
        self._running_state = robot_spec.state(
            signals={completion_signal: wp.array([False], dtype=wp.bool, device="cpu")}
        )
        self._completed_state = robot_spec.state(
            signals={completion_signal: wp.array([True], dtype=wp.bool, device="cpu")}
        )
        self._trajectory = None

        # Time when the trajectory starts to run in the sim/real world.
        self._start_time = None

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the shared robot interface."""
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Set the trajectory start time for the current trajectory.

        Sets the start time for the current trajectory to the provided time `t`. This
        must be called after `set_trajectory()` and before the first call to `forward()`.

        Args:
            estimated_state: Current estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controller.

        Returns:
            True if reset succeeded, False if no trajectory is set or the supplied states have incompatible specs.
        """
        self._start_time = None
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        # If there is no trajectory, this is not ready to run.
        if self._trajectory is None:
            log.warning("TrajectoryFollower: reset failed because no trajectory has been set.", capture_source=True)
            return False

        # Set the start time to the present time.
        self._start_time = t
        return True

    @ovpc.profile(
        name="TrajectoryFollower.forward",
        category="isaacsim.robot_motion.motion_generation",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Compute the desired robot state from the trajectory at the current time.

        Args:
            estimated_state: Current estimated state of the robot.
            setpoint_state: Optional setpoint state of the robot.
            t: Current clock time (simulation or real).
            **kwargs: Additional keyword arguments for the controller.

        Returns:
            Target state with completion False while running, or completion True without
            commands after finishing. None indicates invalid inputs, missing initialization,
            a stale clock, or an invalid trajectory result.

        Example:

        .. code-block:: python

            >>> follower.set_trajectory(trajectory)
            >>> follower.reset(t=0.0)
            >>> target = follower.forward(t=t)
            >>> if target is None:
            ...     print("Controller could not produce a valid result.")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if self._completed:
            return self._completed_state
        if (self._trajectory is None) or (self._start_time is None):
            log.warning(
                "TrajectoryFollower: forward failed because no trajectory is set or reset() was not called.",
                capture_source=True,
            )
            return None

        # get the time since the trajectory started:
        trajectory_time = t - self._start_time

        if trajectory_time < 0.0:
            # The clock is stale (time cannot move backwards).
            self._start_time = None
            self._trajectory = None
            log.warning(
                f"TrajectoryFollower: forward failed because trajectory time {trajectory_time} "
                "is before the start time (stale clock).",
                capture_source=True,
            )
            return None

        if trajectory_time > self._trajectory.duration:
            # Documented behavior: the trajectory is complete (time is beyond its end point).
            # Clear the trajectory and keep reporting completion until another is set.
            self._start_time = None
            self._trajectory = None
            self._completed = True
            return self._completed_state

        # read the trajectory, and return the desired joint states.
        return combine_robot_states(self._trajectory.get_target_state(trajectory_time), self._running_state)

    def set_trajectory(self, trajectory: Trajectory) -> None:
        """Set the trajectory to follow.

        Sets the trajectory and clears completion and the start time. Call `reset()` after setting
        the trajectory to initialize the start time before calling `forward()`.

        Args:
            trajectory: The trajectory to follow.

        Raises:
            ValueError: If the trajectory's RobotSpec differs from the follower's.
        """
        if trajectory.robot_spec != self.robot_spec:
            raise ValueError("Trajectory and follower must have equal RobotSpecs.")
        self._trajectory = trajectory
        self._start_time = None
        self._completed = False

    def has_trajectory(self) -> bool:
        """Check if the trajectory follower has a trajectory set.

        Returns:
            True if a trajectory is set, False otherwise.
        """
        return self._trajectory is not None
