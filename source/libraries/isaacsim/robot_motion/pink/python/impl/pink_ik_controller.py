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

"""Control robot joints with Pink differential inverse kinematics."""

from __future__ import annotations

import warnings
from collections.abc import Callable
from typing import Any

import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import pink
import pink.tasks
import pinocchio as pin
from pink.barriers import Barrier
from pink.limits import Limit
from pink.tasks import Task

from ._logging import get_logger
from .configuration_loader import PinkRobot
from .utils import (
    isaac_sim_position_quaternion_to_se3,
    map_joint_positions_to_pinocchio,
    map_pinocchio_velocity_to_joint_state,
    se3_to_isaac_sim_position_quaternion,
)


class PinkIKController(mg.BaseController):
    """Reactive inverse kinematics controller using PINK's differential IK solver.

    Implements the ``BaseController`` interface by wrapping PINK's ``solve_ik`` into a
    closed-loop reactive controller. On each ``forward()`` call the controller:

    1. Updates the Pinocchio configuration from the estimated robot state.
    2. Updates task targets from the setpoint (end-effector pose, posture, etc.).
    3. Solves the QP to obtain a joint velocity.
    4. Integrates the velocity and returns the result as a ``RobotState``.

    The controller manages a ``FrameTask`` for end-effector tracking and an optional
    ``PostureTask`` for joint regularization. Users may supply additional PINK tasks,
    limits, and barriers through the constructor. Site targets accept native ``xyzw``
    states. Partial targets
    preserve the unspecified component of the last target, or the measured pose
    when no target has been set.

    Model joints outside ``pink_robot.controlled_joint_names`` have zero velocity
    in the IK solve. Their positions follow available estimated-state feedback;
    without feedback they retain their last measured value, or ``pink_robot.q0``
    if no measurement has been received since reset.
    The controlled joint selection is captured at construction; later changes to
    the supplied robot's joint-name list do not change this controller's commands.

    Args:
        pink_robot: Robot loaded via :func:`load_pink_robot` or :func:`load_pink_supported_robot`.
        robot_spec: Joint, site, and signal interface shared by the controller and its states.
        tool_frame: Pinocchio frame name for the end-effector. If ``None``, the last frame
            in the model is used.
        position_cost: Cost weight(s) for the end-effector position task, in [cost]/[m].
            Scalar or 3D vector for anisotropic weighting.
        orientation_cost: Cost weight(s) for the end-effector orientation task, in [cost]/[rad].
            Scalar or 3D vector for anisotropic weighting.
        posture_cost: Cost weight for the posture regularization task, in [cost]/[rad].
            Set to 0.0 or ``None`` to disable.
        damping: Tikhonov regularization added to the QP Hessian for numerical stability.
        gain: Proportional gain for all managed tasks (0.0 to 1.0). A value of 1.0
            corresponds to dead-beat control (full error correction per step).
        lm_damping: Levenberg-Marquardt damping for the frame task.
        solver: QP solver backend name (e.g. ``"osqp"``, ``"clarabel"``).
        extra_tasks: Additional PINK Task instances to include in the QP objective.
        extra_limits: Additional PINK Limit instances beyond the default configuration
            and velocity limits.
        extra_barriers: PINK Barrier instances for safety constraints (e.g.
            ``SelfCollisionBarrier``, ``PositionBarrier``, ``BodySphericalBarrier``).
        pre_step_callback: Called with the measured configuration and supplied setpoint,
            in that order, after configuration and target updates and before the IK solve.
            Use this to update targets on additional tasks. Pass ``None`` to omit the callback.
        dt: Integration timestep in seconds used for ``solve_ik``.
        joint_limit_tolerance: Maximum measured overshoot clipped to a bounded joint limit,
            in radians for revolute joints or meters for prismatic joints.
            Larger violations propagate Pink's limit exception; zero disables tolerance.

    Raises:
        ValueError: Controlled joints or the tool frame do not match the supplied spaces/model,
            or the joint-limit tolerance is negative or nonfinite.
        RuntimeError: The model has no frames from which to select a default tool frame.
        pink.exceptions.TaskDefinitionError: A frame-task cost is negative or has an invalid dimension.

    Example:

        .. code-block:: python

            >>> import numpy as np
            >>> import warp as wp
            >>> from isaacsim.robot_motion import motion_generation as mg
            >>> from isaacsim.robot_motion.pink import PinkIKController, load_pink_supported_robot

            >>> robot = load_pink_supported_robot("franka")
            >>> controller = PinkIKController(
            ...     pink_robot=robot,
            ...     robot_spec=mg.RobotSpec(joint_space=robot.controlled_joint_names, site_space=["panda_hand"]),
            ...     tool_frame="panda_hand",
            ...     dt=1.0 / 60.0,
            ... )
            >>> q = np.clip(robot.q0, robot.model.lowerPositionLimit, robot.model.upperPositionLimit)
            >>> estimated_state = controller.robot_spec.joint_state(
            ...     positions=wp.array(q, dtype=wp.float32), as_robot_state=True,
            ... )
            >>> controller.reset(estimated_state=estimated_state, t=0.0)
            True
    """

    def __init__(
        self,
        pink_robot: PinkRobot,
        robot_spec: mg.RobotSpec,
        *,
        tool_frame: str | None = None,
        position_cost: float | list[float] = 1.0,
        orientation_cost: float | list[float] = 1.0,
        posture_cost: float | None = 1e-3,
        damping: float = 1e-12,
        gain: float = 1.0,
        lm_damping: float = 0.0,
        solver: str = "osqp",
        extra_tasks: list[Task] | None = None,
        extra_limits: list[Limit] | None = None,
        extra_barriers: list[Barrier] | None = None,
        pre_step_callback: Callable[[pink.Configuration, mg.RobotState | None], None] | None = None,
        dt: float,
        joint_limit_tolerance: float = 1e-3,
    ) -> None:
        if not isinstance(robot_spec, mg.RobotSpec):
            raise ValueError("robot_spec must be a RobotSpec.")
        robot_joint_space = robot_spec.joint_space
        robot_site_space = robot_spec.site_space
        if not set(pink_robot.controlled_joint_names).issubset(set(robot_joint_space)):
            raise ValueError(
                f"PINK controlled joints {pink_robot.controlled_joint_names} "
                f"are not a subset of robot_joint_space {robot_joint_space}."
            )
        missing_joints = [
            name for name in pink_robot.controlled_joint_names if not pink_robot.model.existJointName(name)
        ]
        if missing_joints:
            raise ValueError(f"PINK controlled joints are missing from the Pinocchio model: {missing_joints}.")

        if not np.isfinite(joint_limit_tolerance) or joint_limit_tolerance < 0:
            raise ValueError("joint_limit_tolerance must be finite and nonnegative.")
        self._joint_limit_tolerance = joint_limit_tolerance
        self._joint_position_indices: dict[tuple[str, ...], dict[str, int]] = {}
        self._controlled_joint_names = tuple(pink_robot.controlled_joint_names)
        self._model_joint_names = frozenset(pink_robot.model.names[1:])
        self._uncontrolled_velocity_indices = np.array(
            [
                index
                for name, joint in zip(pink_robot.model.names[1:], pink_robot.model.joints[1:], strict=True)
                if name not in self._controlled_joint_names
                for index in range(joint.idx_v, joint.idx_v + joint.nv)
            ],
            dtype=int,
        )
        self._velocity_constraints = (
            [_ZeroVelocityTask(np.eye(pink_robot.model.nv)[self._uncontrolled_velocity_indices])]
            if self._uncontrolled_velocity_indices.size
            else None
        )
        self._pink_robot = pink_robot
        self._robot_spec = robot_spec
        self._robot_joint_space = robot_joint_space
        self._solver = solver
        self._damping = damping
        self._dt = dt

        # Resolve tool frame
        self._tool_frame = tool_frame
        if self._tool_frame is None:
            # Use the last operational frame in the model (heuristic for EE)
            frame_names = [pink_robot.model.frames[i].name for i in range(pink_robot.model.nframes)]
            if not frame_names:
                raise RuntimeError("Pinocchio model has no frames. Cannot determine tool frame.")
            self._tool_frame = frame_names[-1]

        if self._tool_frame not in robot_site_space:
            raise ValueError(f"Tool frame '{self._tool_frame}' is not in robot_site_space {robot_site_space}.")

        # Verify the frame exists in the Pinocchio model
        if not pink_robot.model.existFrame(self._tool_frame):
            raise ValueError(
                f"Frame '{self._tool_frame}' does not exist in the Pinocchio model. "
                f"Available frames: {[pink_robot.model.frames[i].name for i in range(pink_robot.model.nframes)]}"
            )

        # Create the end-effector frame task
        self._frame_task = pink.tasks.FrameTask(
            self._tool_frame,
            position_cost=position_cost,
            orientation_cost=orientation_cost,
            gain=gain,
            lm_damping=lm_damping,
        )

        # Optionally create posture task
        self._posture_task = None
        if posture_cost is not None and posture_cost > 0.0:
            self._posture_task = pink.tasks.PostureTask(cost=posture_cost, gain=gain)

        self._extra_tasks = list(extra_tasks) if extra_tasks else []
        self._extra_limits = list(extra_limits) if extra_limits else []
        self._extra_barriers = list(extra_barriers) if extra_barriers else []
        self._pre_step_callback = pre_step_callback

        # Internal state, initialized on reset()
        self._configuration: pink.Configuration | None = None
        self._q: np.ndarray | None = None

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Return the shared joint and site interface."""
        return self._robot_spec

    def get_frame_task(self) -> pink.tasks.FrameTask:
        """Get the end-effector FrameTask for external configuration.

        Returns:
            The PINK FrameTask controlling end-effector tracking.

        Example:

            .. code-block:: python

                >>> controller.get_frame_task().frame
                'panda_hand'
        """
        return self._frame_task

    def get_posture_task(self) -> pink.tasks.PostureTask | None:
        """Get the PostureTask if configured, for external target updates.

        Returns:
            The PINK PostureTask, or None if posture regularization is disabled.

        Example:

            .. code-block:: python

                >>> posture_task = controller.get_posture_task()
                >>> if posture_task is not None:
                ...     posture_task.set_target(q)
                >>> posture_task is not None
                True
        """
        return self._posture_task

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> mg.RobotState | None:
        """Compute desired joint positions by solving the differential IK QP.

        Updates the Pinocchio configuration from ``estimated_state``, sets task targets
        from ``setpoint_state``, solves the QP, and integrates the resulting velocity.

        Args:
            estimated_state: Current estimated robot state, or None if feedback is unavailable.
            setpoint_state: Desired setpoint containing target site poses and/or joint
                posture targets. The tool frame must match the frame configured at init.
                Pass ``None`` to retain the current targets.
            t: Simulation clock time, unused by the stateless QP.
            **kwargs: Additional arguments (unused).

        Returns:
            RobotState containing desired joint positions and velocities for the
            controlled joints, or None if initialization or required state data is missing.

        Raises:
            ValueError: A target pose is invalid, a joint vector has the wrong size,
                or a reported model joint has unsupported dimensions.
            pink.exceptions.NotWithinConfigurationLimits: Measured joint limits are exceeded
                beyond the configured tolerance.
            pink.exceptions.NoSolutionFound: The solver cannot find a feasible IK solution.
            qpsolvers.exceptions.SolverNotFound: The requested solver backend is unavailable.
            pink.exceptions.TargetNotSet: An additional task has no target.

        Errors from additional tasks, limits, barriers, callbacks, and solver backends
        propagate unchanged to the caller.

        Example:

            .. code-block:: python

                >>> command = controller.forward(estimated_state=estimated_state, t=1.0 / 60.0)
                >>> command is not None
                True
                >>> list(command.joints.position_names) == robot.controlled_joint_names
                True
        """
        if not mg.check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if self._configuration is None:
            get_logger().warning("PinkIKController: forward failed because reset() has not been called.")
            return None

        # Update configuration from estimated state
        configuration_update = self._update_configuration_from_state(estimated_state)
        if configuration_update is None:
            get_logger().warning(
                "PinkIKController: forward failed because required controlled joint positions "
                "are missing from estimated_state."
            )
            return None
        q, current_joint_positions = configuration_update

        # Update task targets from setpoint
        if setpoint_state is not None:
            self._update_targets_from_setpoint(setpoint_state)

        # Let user update extra task targets with the current configuration
        if self._pre_step_callback is not None:
            self._pre_step_callback(self._configuration, setpoint_state)

        # Assemble tasks
        tasks = [self._frame_task]
        if self._posture_task is not None:
            tasks.append(self._posture_task)
        tasks.extend(self._extra_tasks)

        limits = self._get_limits()

        # Solver and configuration errors propagate with their original diagnostics.
        velocity = _solve_ik(
            self._configuration,
            tasks,
            dt=self._dt,
            solver=self._solver,
            damping=self._damping,
            limits=limits,
            barriers=self._extra_barriers if self._extra_barriers else None,
            constraints=self._velocity_constraints,
        )

        # Remove numerical residuals from the hard zero-velocity constraints.
        velocity[self._uncontrolled_velocity_indices] = 0.0
        # Keep internal state measured; integration is only for the returned command.
        q_integrated = pin.integrate(self._pink_robot.model, q, velocity * self._dt)

        return mg.RobotState(
            robot_spec=self.robot_spec,
            joints=map_pinocchio_velocity_to_joint_state(
                velocity=velocity,
                model=self._pink_robot.model,
                controlled_joint_names=list(self._controlled_joint_names),
                robot_joint_space=self._robot_joint_space,
                dt=self._dt,
                q_current=q,
                current_joint_positions=current_joint_positions,
                q_integrated=q_integrated,
            ),
        )

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: Any,
    ) -> bool:
        """Initialize the controller from the current robot state.

        Creates the PINK Configuration from ``estimated_state`` joint positions, sets
        the posture task target to the current configuration, and initializes the
        frame task target from the current end-effector pose.

        Args:
            estimated_state: Current estimated robot state, or None if feedback is unavailable.
            setpoint_state: Initial setpoint (currently unused during reset).
            t: Current simulation clock time (unused).
            **kwargs: Additional arguments (unused).

        Returns:
            True if reset succeeded, False if a state has an incompatible spec or required joint positions are missing.

        Raises:
            ValueError: A reported model joint has unsupported dimensions or a configuration vector has the wrong size.

        Example:

            .. code-block:: python

                >>> controller.reset(estimated_state=estimated_state, t=0.0)
                True
        """
        self._configuration = None
        self._q = None
        if not mg.check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        joint_positions = self._extract_joint_positions(estimated_state)
        if joint_positions is None:
            get_logger().warning(
                "PinkIKController: reset failed because required controlled joint positions "
                "are missing from estimated_state."
            )
            return False

        q = map_joint_positions_to_pinocchio(
            joint_names=list(joint_positions.keys()),
            joint_positions=np.array(list(joint_positions.values())),
            model=self._pink_robot.model,
            q_current=self._pink_robot.q0.copy(),
        )

        q = self._clip_joint_limit_overshoot(q)
        configuration = pink.Configuration(
            self._pink_robot.model,
            self._pink_robot.data,
            q,
            collision_model=self._pink_robot.collision_model,
            collision_data=(
                self._pink_robot.collision_data.copy() if self._pink_robot.collision_data is not None else None
            ),
        )

        # Initialize frame task target to current EE pose
        self._frame_task.set_target_from_configuration(configuration)

        # Initialize posture task target to current configuration
        if self._posture_task is not None:
            self._posture_task.set_target_from_configuration(configuration)

        self._q = q
        self._configuration = configuration
        return True

    def _extract_joint_positions(self, state: mg.RobotState | None) -> dict[str, float] | None:
        """Extract available model joint positions from a RobotState.

        Args:
            state: Robot state containing joint positions, or None if unavailable.

        Returns:
            Mapping from model joint names to positions, or None if any controlled
            joint position is missing. Uncontrolled joint positions are optional.
        """
        if state is None or state.joints is None:
            return None

        names = tuple(state.joints.position_names)
        indices = self._joint_position_indices.get(names)
        if indices is None:
            indices = {name: index for index, name in enumerate(names)}
            # Retain the latest layout; a caller can change names/order between steps.
            self._joint_position_indices = {names: indices}
        if not all(name in indices for name in self._controlled_joint_names):
            return None
        positions = state.joints.positions.numpy()
        return {name: float(positions[index]) for name, index in indices.items() if name in self._model_joint_names}

    def _clip_joint_limit_overshoot(self, q: np.ndarray) -> np.ndarray:
        """Clip small measured excursions while leaving larger violations for Pink.

        Args:
            q: Measured Pinocchio configuration.

        Returns:
            Configuration with tolerated bounded-joint overshoot clipped to its limit.
        """
        model = self._pink_robot.model
        for joint in model.joints:
            if joint.nq != 1 or joint.nv != 1:
                continue
            index = joint.idx_q
            lower, upper = model.lowerPositionLimit[index], model.upperPositionLimit[index]
            if upper <= lower:
                continue
            value = q[index]
            if lower - self._joint_limit_tolerance <= value < lower:
                q[index] = lower
            elif upper < value <= upper + self._joint_limit_tolerance:
                q[index] = upper
        return q

    def _update_configuration_from_state(self, state: mg.RobotState | None) -> tuple[np.ndarray, np.ndarray] | None:
        """Update the PINK configuration from estimated joint positions.

        Args:
            state: Robot state containing current joint positions, or None if unavailable.

        Returns:
            Tuple containing the updated Pinocchio configuration and ordered Isaac Sim
            joint positions, or None if controlled joint positions cannot be extracted.
        """
        joint_positions = self._extract_joint_positions(state)
        if joint_positions is None:
            return None

        positions = np.array(list(joint_positions.values()))
        q = map_joint_positions_to_pinocchio(
            joint_names=list(joint_positions.keys()),
            joint_positions=positions,
            model=self._pink_robot.model,
            q_current=self._q,
        )
        q = self._clip_joint_limit_overshoot(q)
        self._configuration.update(q)
        self._q = q
        return q, np.array([joint_positions[name] for name in self._controlled_joint_names])

    def _update_targets_from_setpoint(self, setpoint: mg.RobotState) -> None:
        """Update task targets from the setpoint state.

        Args:
            setpoint: Robot state containing site pose and joint posture targets.
        """
        # Update frame task from site poses
        if setpoint.sites is not None:
            tool_position = self._extract_tool_position(setpoint)
            tool_orientation = self._extract_tool_orientation(setpoint)

            if tool_position is not None and tool_orientation is not None:
                target_se3 = isaac_sim_position_quaternion_to_se3(tool_position, tool_orientation)
                self._frame_task.set_target(target_se3)
            elif tool_position is not None or tool_orientation is not None:
                # Preserve the unspecified component of the last requested pose.
                current_target = self._frame_task.transform_target_to_world
                if current_target is None:
                    current_target = self._configuration.get_transform_frame_to_world(self._tool_frame)
                if tool_position is not None:
                    _, orientation = se3_to_isaac_sim_position_quaternion(current_target)
                    target_se3 = isaac_sim_position_quaternion_to_se3(tool_position, orientation)
                else:
                    target_se3 = isaac_sim_position_quaternion_to_se3(current_target.translation, tool_orientation)
                self._frame_task.set_target(target_se3)

        # Update posture task from joint targets
        if self._posture_task is not None and setpoint.joints is not None:
            positions = setpoint.joints.positions
            if positions is not None:
                values = positions.numpy()
                joint_positions = {
                    name: float(values[index])
                    for index, name in enumerate(setpoint.joints.position_names)
                    if name in self._controlled_joint_names
                }
                if joint_positions:
                    previous = self._posture_task.target_q
                    q_target = map_joint_positions_to_pinocchio(
                        joint_names=list(joint_positions),
                        joint_positions=np.array(list(joint_positions.values())),
                        model=self._pink_robot.model,
                        q_current=previous if previous is not None else self._configuration.q,
                    )
                    self._posture_task.set_target(q_target)

    def _get_limits(self) -> list[Limit] | None:
        """Get the flat PINK limit list for `solve_ik`.

        PINK owns the limit objects and expects `limits` to be `None` or an
        iterable of Limit objects. Passing a
        non-None iterable replaces PINK's defaults, so custom limits must be
        appended after the model's default limit objects.

        Returns:
            PINK limit objects with extra limits appended, or None to use PINK's
            default limits.
        """
        if not self._extra_limits:
            return None

        model = self._configuration.model
        configuration_limit = model.configuration_limit
        velocity_limit = model.velocity_limit
        floating_base_velocity_limit = getattr(model, "floating_base_velocity_limit", None)

        limits_for_pink = [configuration_limit, velocity_limit]
        if floating_base_velocity_limit is not None:
            limits_for_pink.append(floating_base_velocity_limit)
        limits_for_pink.extend(self._extra_limits)
        return limits_for_pink

    def _extract_tool_position(self, state: mg.RobotState) -> np.ndarray | None:
        """Extract tool frame position from a RobotState's sites.

        Args:
            state: Robot state containing site positions.

        Returns:
            Tool frame position, or None if site data or the tool frame is missing.
        """
        if state.sites is None or self._tool_frame not in state.sites.position_names:
            return None
        idx = state.sites.position_names.index(self._tool_frame)
        return state.sites.positions.numpy()[idx]

    def _extract_tool_orientation(self, state: mg.RobotState) -> np.ndarray | None:
        """Extract tool frame orientation from a RobotState's sites.

        Args:
            state: Robot state containing site orientations.

        Returns:
            Tool frame orientation in xyzw order, or None if site data or the tool frame is missing.
        """
        if state.sites is None or self._tool_frame not in state.sites.orientation_names:
            return None
        idx = state.sites.orientation_names.index(self._tool_frame)
        return state.sites.orientations.numpy()[idx]


class _ZeroVelocityTask(Task):
    """Constrain selected tangent-space components to zero displacement.

    Args:
        projection: Rows of the tangent-space identity selecting uncommanded velocities.
    """

    def __init__(self, projection: np.ndarray) -> None:
        super().__init__()
        self._projection = projection

    def __repr__(self) -> str:
        """Return a description of the constrained velocity dimensions.

        Returns:
            Task name and number of constrained components.
        """
        return f"_ZeroVelocityTask(dimensions={self._projection.shape[0]})"

    def compute_error(self, configuration: pink.Configuration) -> np.ndarray:
        """Return zero feedback for the velocity constraint.

        Args:
            configuration: Current configuration (unused).

        Returns:
            Zero displacement for every selected velocity component.
        """
        return np.zeros(self._projection.shape[0])

    def compute_jacobian(self, configuration: pink.Configuration) -> np.ndarray:
        """Select the uncommanded velocity components.

        Args:
            configuration: Current configuration (unused).

        Returns:
            Constant tangent-space projection matrix.
        """
        return self._projection


def _solve_ik(
    configuration: pink.Configuration,
    tasks: list[Task],
    *,
    dt: float,
    solver: str,
    damping: float,
    limits: list[Limit] | None,
    barriers: list[Barrier] | None,
    constraints: list[Task] | None = None,
) -> np.ndarray:
    """Delegate IK to Pink, suppressing only OSQP sparse-conversion warnings.

    Args:
        configuration: PINK configuration at the current robot state.
        tasks: PINK task objective list.
        dt: Integration timestep in seconds.
        solver: QP solver backend name.
        damping: Tikhonov regularization passed to PINK.
        limits: PINK limit objects, or None for PINK defaults.
        barriers: PINK barrier constraints, or None when no barriers are active.
        constraints: PINK tasks enforced as hard equality constraints, or None.

    Returns:
        Joint velocity solution in Pinocchio tangent space.
    """
    with warnings.catch_warnings():
        if solver == "osqp":
            warnings.filterwarnings(
                "ignore",
                message=r"Converted matrix '[PGA]' of your problem to scipy\.sparse\.csc_matrix to pass it to solver 'osqp'",
                category=UserWarning,
            )
        return pink.solve_ik(
            configuration,
            tasks,
            dt=dt,
            solver=solver,
            damping=damping,
            limits=limits,
            barriers=barriers,
            constraints=constraints,
        )
