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

"""Motion-generation controller for LEAPP exports."""

from __future__ import annotations

from pathlib import Path

import carb
from isaacsim.robot_motion.experimental.motion_generation import check_robot_state_specs
from isaacsim.robot_motion.experimental.motion_generation.impl.base_controller import BaseController
from isaacsim.robot_motion.experimental.motion_generation.impl.types import RobotSpec, RobotState
from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import (
    _bind_joint_ports,
    _bind_signal_ports,
    _bind_spatial_ports,
    _group_external_ports,
    _read_external_ports,
)
from isaacsim.robot_motion.leapp_deploy.impl.leapp_transfer import (
    _gather_joint_inputs,
    _gather_signal_inputs,
    _gather_spatial_inputs,
    _scatter_joint_outputs,
    _scatter_signal_outputs,
    _scatter_spatial_outputs,
)


class LeappController(BaseController):
    """Run an exported policy against a caller-supplied robot interface.

    Calls are sequential. Each forward call executes one policy tick; `t` does not
    schedule execution. Frame references are not interpreted or transformed.
    LEAPP selects model devices; inputs are transferred to their consuming node's
    device when necessary. Desired values retain their output devices.

    Args:
        export_path: Exported LEAPP YAML file. Referenced model paths are resolved relative to this file.
        robot_spec: Joint names, frame names, and signal declarations shared by the input and output states.

    Raises:
        OSError: If the YAML or a referenced artifact cannot be read.
        ImportError: If a required runtime dependency is unavailable.
        ValueError: If the export is invalid, its tensor interface is unsupported or ambiguous,
            or its inputs and outputs cannot bind to the supplied specification.
        RuntimeError: If a model backend cannot load or initialize the exported policy.

    Example:

        .. code-block:: python

            from isaacsim.robot_motion.leapp_deploy import LeappController, create_minimal_robot_spec

            export_path = "policy/policy.yaml"
            spec = create_minimal_robot_spec(export_path)
            controller = LeappController(export_path, robot_spec=spec)
            controller.reset(t=0.0)
    """

    def __init__(self, export_path: str | Path, *, robot_spec: RobotSpec) -> None:
        input_descriptions, output_descriptions = _read_external_ports(export_path)
        groups = _group_external_ports(input_descriptions, output_descriptions)
        self._joint_bindings = _bind_joint_ports(*groups["joints"], robot_spec.joint_space)
        self._spatial_bindings = _bind_spatial_ports(*groups["sites"], robot_spec.site_space)
        self._signal_bindings = _bind_signal_ports(*groups["signals"], robot_spec.signals)
        self._robot_spec = robot_spec

        # Loading models, graph execution, and feedback storage belong to LEAPP.
        from leapp import InferenceManager

        self._manager = InferenceManager(str(Path(export_path).resolve()))

    @property
    def robot_spec(self) -> RobotSpec:
        """Return the robot interface supplied at construction.

        Returns:
            The specification shared by the controller's input and output states.

        Example:

            .. code-block:: python

                # With a previously constructed LeappController:
                spec = controller.robot_spec
                print(spec.joint_space)
                print(spec.site_space)
        """
        return self._robot_spec

    def forward(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> RobotState | None:
        """Gather state, execute one policy tick, and scatter a fresh desired state.

        Missing or incompatible input state returns None without running inference.
        Invalid model outputs and inference failures propagate to the caller.
        The returned state contains commands; this method does not apply them to a simulated robot.

        Args:
            estimated_state: Measured values for inputs not marked as setpoints. May be omitted
                when the policy does not require measured inputs.
            setpoint_state: Requested values for inputs marked as setpoints. May be omitted
                when the policy does not require setpoint inputs.
            t: Simulation time supplied through the controller interface. It does not schedule
                inference; each call runs one policy tick.
            **kwargs: Unused additional controller arguments.

        Returns:
            A desired RobotState containing the policy's outputs, or None if supplied state
            specifications are incompatible or required input values are missing or invalid.
            Rejected inputs do not advance policy feedback.

        Raises:
            ValueError: If policy outputs have incompatible shapes, data types, or device combinations.
            RuntimeError: If model execution or a tensor device operation fails.

        Example:

            .. code-block:: python

                import warp as wp

                # For a constructed controller whose only inputs are joint positions and velocities:
                spec = controller.robot_spec
                estimated_state = spec.joint_state(
                    positions=wp.zeros(len(spec.joint_space), dtype=wp.float32, device="cpu"),
                    velocities=wp.zeros(len(spec.joint_space), dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                desired_state = controller.forward(estimated_state=estimated_state, t=0.0)
                if desired_state is not None and desired_state.joints is not None:
                    print(desired_state.joints.positions)
        """
        import torch

        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return None

        # Gather every required input before allowing LEAPP to advance its feedback.
        try:
            inputs = _gather_joint_inputs(
                self._joint_bindings["inputs"], self.robot_spec, estimated_state, setpoint_state
            )
            inputs.update(
                _gather_spatial_inputs(
                    self._spatial_bindings["inputs"],
                    self.robot_spec,
                    estimated_state,
                    setpoint_state,
                )
            )
            inputs.update(
                _gather_signal_inputs(
                    self._signal_bindings["inputs"],
                    self.robot_spec,
                    estimated_state,
                    setpoint_state,
                )
            )
        except ValueError as error:
            carb.log_warn(f"LeappController: cannot gather policy inputs: {error}")
            return None
        with torch.no_grad():
            inputs = {key: value.to(self._manager.nodes[key.split("/")[0]].device) for key, value in inputs.items()}
            outputs = self._manager.run_policy(inputs)
            return RobotState(
                self.robot_spec,
                joints=_scatter_joint_outputs(self._joint_bindings["outputs"], outputs, self.robot_spec),
                sites=_scatter_spatial_outputs(self._spatial_bindings["outputs"], outputs, self.robot_spec),
                signals=_scatter_signal_outputs(self._signal_bindings["outputs"], outputs, self.robot_spec),
            )

    def reset(
        self,
        *,
        estimated_state: RobotState | None = None,
        setpoint_state: RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Restore exported graph feedback; no state values are required to initialize it.

        Return False for incompatible supplied states. Hidden state inside model
        implementations is outside LEAPP's graph-buffer reset contract.

        Args:
            estimated_state: Optional state whose specification is checked for compatibility.
                Its values are not used to initialize feedback.
            setpoint_state: Optional state whose specification is checked for compatibility.
                Its values are not used to initialize feedback.
            t: Simulation time supplied through the controller interface; unused by reset.
            **kwargs: Unused additional controller arguments.

        Returns:
            True after restoring exported feedback values. Returns False with a warning if
            either supplied state has an incompatible specification; feedback is then unchanged.

        Raises:
            RuntimeError: If resetting the policy's tensor buffers fails.

        Example:

            .. code-block:: python

                # Reset a previously constructed controller at an episode boundary.
                if not controller.reset(t=0.0):
                    raise RuntimeError("Controller reset failed")
        """
        if not check_robot_state_specs(self.robot_spec, estimated_state, setpoint_state):
            return False
        self._manager.reset()
        return True
