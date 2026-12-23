# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""One policy update per externally scheduled controller call."""

from __future__ import annotations

import numpy as np
import warp as wp
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from isaacsim.robot_motion.motion_generation import (
    BaseController,
    JointState,
    RobotSpec,
    RobotState,
    SpatialState,
    check_robot_state_specs,
)

from . import kernels
from .binding import BoundPolicy
from .execution import DeviceWork
from .model import PolicyModel

log = Logger("isaacsim.robot_motion.policy")


class IsaacLabPolicyController(BaseController):
    """Own episode history, previous raw actions, and persistent command storage.

    State, observation, and action values use float32 on the bound device. CUDA commands
    are ordered on the invoking Warp stream. Fault flags use int32 and joint-validity
    masks use booleans. The model consumes ``(1, observation_width)`` and returns borrowed
    ``(1, action_width)`` data. A latched fault replaces invalid outputs with the descriptor's
    zero-action command until reset. Inspect ``fault`` for diagnostics.

    Args:
        model: Prepared device-buffer inference provider.
        interface: Bound descriptor and joint layout.
        robot_spec: Robot interface with the same joint order as the bound descriptor.
        root_site_name: Site used for base measurements and velocity commands. Defaults to "root".

    Raises:
        ValueError: The joint order differs from the binding or the root site is absent from the spec.

    Example:
        >>> controller = IsaacLabPolicyController(model, interface, robot_spec=spec)
        >>> controller.reset(t=0.0)
        True
        >>> desired = controller.forward(estimated_state=state, setpoint_state=command, t=0.0)
    """

    def __init__(
        self, model: PolicyModel, interface: BoundPolicy, robot_spec: RobotSpec, *, root_site_name: str = "root"
    ) -> None:
        if tuple(robot_spec.joint_space) != interface.joint_names:
            raise ValueError("RobotSpec joint order differs from the bound policy.")
        if root_site_name not in robot_spec.site_space:
            raise ValueError(f"Root site {root_site_name!r} is missing from RobotSpec.site_space.")
        self._robot_spec = robot_spec
        self._root_site_name = root_site_name
        self._root_index = robot_spec.site_space.index(root_site_name)
        self._model = model
        self._binding = interface
        self._required_positions = frozenset(
            name
            for term in interface.binding.observation_terms
            if term.semantic in {"joint_pos", "joint_pos_rel"}
            for name in term.joint_names
        )
        self._required_velocities = frozenset(
            name
            for term in interface.binding.observation_terms
            if term.semantic in {"joint_vel", "joint_vel_rel"}
            for name in term.joint_names
        )
        self.device = interface.device

        self.fault = wp.zeros(1, dtype=wp.int32, device=self.device)
        self.observation = wp.zeros((1, interface.observation_width), dtype=wp.float32, device=self.device)
        # A single frame per term has the same layout as the gathered sample.
        self._sample = (
            wp.zeros((1, interface.sample_width), dtype=wp.float32, device=self.device)
            if interface.observation_width > interface.sample_width
            else None
        )
        self._previous = wp.zeros((1, interface.action_width), dtype=wp.float32, device=self.device)
        self._output = wp.zeros((3, len(interface.joint_names)), dtype=wp.float32, device=self.device)
        self._initialize_command()
        valid = [
            [index in selected for index in range(len(interface.joint_names))] for selected in interface.selections
        ]
        self._valid = wp.array(valid, dtype=wp.bool, device="cpu")
        # RobotSpec.spatial_state builds CPU storage; the zero command must be on the bound device.
        sites = len(robot_spec.site_space)
        commanded = np.zeros((sites, 7), dtype=np.bool_)
        commanded[self._root_index, 2:4] = True
        self._zero_command = SpatialState(
            robot_spec.site_space,
            *(wp.zeros((sites, width), dtype=wp.float32, device=self.device) for width in (3, 3, 4, 3, 3, 3, 3)),
            wp.array(commanded, dtype=wp.bool, device="cpu"),
        )
        self._fresh = True
        self._closed = False
        self._work = DeviceWork(self.device)

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the joint and named root-site interface used by the policy."""
        return self._robot_spec

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Clear episode buffers and reset model state without changing the robot.

        The next valid forward call initializes history from its measured state.

        Args:
            estimated_state: Optional state whose spec must match the controller.
            setpoint_state: Optional state whose spec must match the controller.
            t: Unused controller-interface timestamp.
            **kwargs: Unused controller-interface context.

        Returns:
            True after a successful reset, or False if a supplied state has an incompatible spec.
            A rejected reset leaves episode and model state unchanged. Provider errors propagate.

        Raises:
            RuntimeError: The controller is closed.

        Example:

        .. code-block:: python

            # Use a controller initialized with a prepared model and bound interface.
            print(controller.reset(t=0.0))  # True
        """
        self._require_open()
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        with wp.ScopedDevice(self.device), self._work.activate():
            self.fault.zero_()
            self._previous.zero_()
            self.observation.zero_()
            if self._sample is not None:
                self._sample.zero_()
            self._output.zero_()
            self._initialize_command()
            self._model.reset()
        self._fresh = True
        return True

    @ovpc.profile(
        name="IsaacLabPolicyController.forward",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Run one observation, inference, and sparse action update.

        Errors from the selected inference provider propagate to the caller.

        Args:
            estimated_state: Prepared live robot state on the bound device with world-frame root velocities.
            setpoint_state: Root velocities on the bound device encoding ``vx, vy, yaw_rate`` commands, or None for zero.
            t: Unused controller-interface timestamp; scheduling is external.
            **kwargs: Additional context is unsupported.

        Returns:
            Owned sparse command snapshot on the bound device, or None if a supplied state is
            incompatible or lacks required data. A rejected tick leaves observation and action
            history unchanged. Later forward/reset calls do not mutate a returned snapshot.

        Raises:
            ValueError: Additional context was supplied or the model output layout is incompatible.
            RuntimeError: The controller is closed.

        Example:

        .. code-block:: python

            # Use live state and a velocity command with the controller's bound joint order.
            desired = controller.forward(estimated_state=state, setpoint_state=command, t=0.0)
            if desired is not None:
                print(desired.joints.robot_joint_space)
        """
        self._require_open()
        if kwargs:
            raise ValueError("Additional policy context is unsupported.")
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None
        if estimated_state is None or estimated_state.sites is None or estimated_state.joints is None:
            log.warning("Policy observations require root and joint state.")
            return None
        if not self._required_positions.issubset(estimated_state.joints.position_names) or not (
            self._required_velocities.issubset(estimated_state.joints.velocity_names)
        ):
            log.warning("Policy observations require valid measured joint positions and velocities.")
            return None
        root = estimated_state.sites
        command = self._zero_command if setpoint_state is None else setpoint_state.sites
        if command is None:
            log.warning("The policy command must have a root state.")
            return None
        inputs = [estimated_state.joints.data_array]
        for field, names, data in (
            ("estimated_state orientation", root.orientation_names, root.orientation_data),
            ("estimated_state linear velocity", root.linear_velocity_names, root.linear_velocity_data),
            ("estimated_state angular velocity", root.angular_velocity_names, root.angular_velocity_data),
            ("setpoint_state linear velocity", command.linear_velocity_names, command.linear_velocity_data),
            ("setpoint_state angular velocity", command.angular_velocity_names, command.angular_velocity_data),
        ):
            if self._root_site_name not in names:
                log.warning(f"Missing {field} for root site {self._root_site_name!r}.")
                return None
            inputs.append(data[self._root_index : self._root_index + 1])
        shapes = [(3, len(self._binding.joint_names)), (1, 4), (1, 3), (1, 3), (1, 3), (1, 3)]
        for array, shape in zip(inputs, shapes, strict=True):
            if (
                array is None
                or array.device != self.device
                or array.dtype != wp.float32
                or array.shape != shape
                or not array.is_contiguous
            ):
                log.warning("Policy state and command buffers must have the prepared float32 layout and device.")
                return None
        inputs = [inputs[0], *(array.reshape((-1,)) for array in inputs[1:])]
        sample = self._sample
        with wp.ScopedDevice(self.device), self._work.activate():
            wp.launch(
                kernels._observe,
                dim=self._binding.sample_width,
                inputs=[
                    *inputs,
                    self._previous,
                    *self._binding.observation_arrays,
                    self.observation if sample is None else sample,
                    self.fault,
                ],
            )
            if sample is not None:
                sample_offset = history_offset = 0
                for term in self._binding.binding.observation_terms:
                    wp.launch(
                        kernels._append_history,
                        dim=term.width,
                        inputs=[
                            sample,
                            self.observation,
                            sample_offset,
                            history_offset,
                            term.width,
                            term.history_length,
                            int(self._fresh),
                        ],
                    )
                    sample_offset += term.width
                    history_offset += term.width * term.history_length
                self._fresh = False
            action = self._model(self.observation)
            if (
                not isinstance(action, wp.array)
                or action.device != self.device
                or action.dtype != wp.float32
                or action.shape != (1, self._binding.action_width)
            ):
                raise ValueError("Policy model must return float32 (1, action_width) on the configured device.")
            wp.launch(
                kernels._check_action,
                dim=self._binding.command_width,
                inputs=[action, self._binding.action_arrays[2], self._binding.action_arrays[3], self.fault],
            )
            wp.launch(
                kernels._decode,
                dim=self._binding.command_width,
                inputs=[action, *self._binding.action_arrays, self.fault, self._output],
            )
            wp.launch(
                kernels._remember_action,
                dim=self._binding.action_width,
                inputs=[action, self.fault, self._previous],
            )
            # Ordinary JointState accessors cache selections, and later updates reuse the controller
            # buffers. Snapshot before handing the stream back.
            return RobotState(
                robot_spec=self.robot_spec,
                joints=JointState(list(self._binding.joint_names), wp.clone(self._output), wp.clone(self._valid)),
            )

    def close(self) -> None:
        """Finish outstanding work and release the provider; repeated calls are safe."""
        if not self._closed:
            self._work.close()
            self._model.close()
            self._closed = True

    def _initialize_command(self) -> None:
        """Seed the descriptor's zero-action targets."""
        rows, indices, offsets, _, low, high, *_ = self._binding.action_arrays
        wp.launch(
            kernels._initialize_command,
            dim=self._binding.command_width,
            inputs=[rows, indices, offsets, low, high, self._output],
            device=self.device,
        )

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("Policy controller is closed.")
