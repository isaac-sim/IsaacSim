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

"""Adapt exported Isaac Lab actuator configs to Newton actuator components."""

from __future__ import annotations

import io
import json
import logging
import os
import tempfile
import warnings
import zipfile

import carb
import warp as wp
from isaacsim.core.experimental.actuators import ActuatorConfig
from newton.actuators import (
    ActuatorControlNeuralLSTM,
    ActuatorControlNeuralMLP,
    ActuatorControlPD,
    ClampingEffortSpeed,
    ClampingMaxEffort,
    ClampingPositionBased,
    CommandInterfaceDelay,
)

from ..env_config import SUPPORTED_NEWTON_ACTUATOR_CLASSES, NewtonActuatorSpec


def _convert_legacy_checkpoint(data: bytes, class_name: str, motor_count: int) -> bytes:
    """Export a legacy TorchScript actuator for the deployment's fixed motor count.

    Args:
        data: TorchScript or pt2 checkpoint bytes.
        class_name: Exported Isaac Lab neural actuator class.
        motor_count: Number of motors evaluated together.

    Returns:
        A pt2 checkpoint with metadata, or the original bytes for non-TorchScript inputs.
    """
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as archive:
            if not any("/code/" in name for name in archive.namelist()):
                return data
    except zipfile.BadZipFile:
        # Let Newton report invalid or unsupported checkpoint formats.
        return data

    import torch

    extra_files = {"metadata.json": ""}
    network = torch.jit.load(io.BytesIO(data), map_location="cpu", _extra_files=extra_files).eval()
    metadata = json.loads(extra_files["metadata.json"] or "{}")
    if not isinstance(metadata, dict):
        raise ValueError("Neural actuator checkpoint metadata must be a JSON object.")

    if class_name == "ActuatorNetLSTM":
        if "num_layers" not in metadata or "hidden_size" not in metadata:
            recurrent_layers = [module for module in network.modules() if module.original_name == "LSTM"]
            if len(recurrent_layers) != 1:
                raise ValueError("LSTM checkpoint must provide num_layers and hidden_size metadata or one LSTM module.")
            metadata.setdefault("num_layers", recurrent_layers[0].num_layers)
            metadata.setdefault("hidden_size", recurrent_layers[0].hidden_size)
        state_shape = (int(metadata["num_layers"]), motor_count, int(metadata["hidden_size"]))
        inputs = (torch.zeros(motor_count, 1, 2), (torch.zeros(state_shape), torch.zeros(state_shape)))
    else:
        inputs = (torch.zeros(motor_count, 2 * len(metadata.get("input_idx", [0]))),)

    class InferenceModule(torch.nn.Module):
        """Expose the frozen TorchScript computation to the eager exporter."""

        def __init__(self, module: torch.jit.ScriptModule) -> None:
            super().__init__()
            self.network = torch.jit.freeze(module)

        def forward(self, *args: object) -> object:
            """Evaluate the original inference graph."""
            return self.network(*args)

    exported = torch.export.export(InferenceModule(network), inputs, strict=False)
    module = exported.module()
    # Frozen TorchScript weights become constants. Register them as buffers so
    # Newton's network.to(device) also moves legacy LSTM weights and scale tensors.
    for name, value in exported.constants.items():
        if isinstance(value, torch.Tensor):
            parent_path, _, leaf = name.rpartition(".")
            parent = module.get_submodule(parent_path)
            delattr(parent, leaf)
            parent.register_buffer(leaf, value)
    exported = torch.export.export(module, inputs, strict=False)
    output = io.BytesIO()
    torch.export.save(exported, output, extra_files={"metadata.json": json.dumps(metadata)})
    return output.getvalue()


def _materialize_checkpoint(data: bytes) -> str:
    """Write an in-memory checkpoint buffer to a temporary ``.pt2`` file.

    Args:
        data: Serialized actuator checkpoint.

    Returns:
        Path to the temporary checkpoint.
    """
    with tempfile.NamedTemporaryFile(suffix=".pt2", delete=False) as tmp:
        tmp.write(data)
        return tmp.name


def build_newton_actuator_configs(
    spec: NewtonActuatorSpec,
    network_data: bytes | None = None,
    *,
    num_robots: int = 1,
    device: str | None = None,
) -> list[tuple[ActuatorConfig, list[str]]]:
    """Build one Newton ``(ActuatorConfig, dof_names)`` group from an exported group.

    Neural actuator checkpoints are accepted as bytes because deployment policies may come
    from Nucleus or other ``omni.client`` paths.

    Args:
        spec: Exported actuator parameters resolved to simulator DOF order.
        network_data: Serialized neural actuator checkpoint, when required.
        num_robots: Number of articulation instances sharing the actuator topology.
        device: Warp device used for actuator component arrays.

    Returns:
        One Newton actuator config paired with its target DOF names.

    Raises:
        ValueError: If an actuator parameter or required checkpoint is invalid.
        NotImplementedError: If the exported actuator class has no Newton adapter.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot.policy.examples.env_config import NewtonActuatorSpec
        >>> from isaacsim.robot.policy.examples.utils.newton_actuators import build_newton_actuator_configs

        >>> spec = NewtonActuatorSpec(
        ...     class_name="IdealPDActuator",
        ...     joints=("joint_1", "joint_2"),
        ...     network_file=None,
        ...     stiffness=(100.0, 120.0),
        ...     damping=(10.0, 12.0),
        ...     effort_limit=(50.0, 60.0),
        ...     velocity_limit=(100.0, 120.0),
        ...     saturation_effort=(50.0, 60.0),
        ... )
        >>> configs = build_newton_actuator_configs(spec, device="cpu")
        >>> configs[0][1]
        ['joint_1', 'joint_2']
    """
    if num_robots < 1:
        raise ValueError(f"num_robots must be positive, got {num_robots}.")

    class_name = spec.class_name
    if class_name not in SUPPORTED_NEWTON_ACTUATOR_CLASSES:
        raise NotImplementedError(f"Actuator class {class_name!r} is not supported by the Newton actuator adapter.")

    if class_name.startswith("ActuatorNet") and network_data is None:
        raise ValueError(f"{class_name} requires a neural actuator checkpoint buffer.")

    network_path = None
    checkpoint_warnings = []
    # Export imports PyTorch's optional FLOP counter even for eager inference.
    # Preserve its warnings at the correct Kit severity when Triton is not bundled.
    export_logger = logging.getLogger("torch.utils.flop_counter")

    def log_export_warning(record: logging.LogRecord) -> bool:
        if record.levelno == logging.WARNING:
            carb.log_warn(f"[{record.name}] {record.getMessage()}")
            return False
        return True

    export_logger.addFilter(log_export_warning)
    try:

        def per_motor(values: tuple[float, ...]) -> object:
            return wp.array(list(values) * num_robots, dtype=wp.float32, device=device)

        if class_name == "ActuatorNetLSTM":
            # The LSTM network keeps its exported weight layout and is stepped inside the
            # engine's pre-physics callback, where no caller scope can wrap it; cuDNN's
            # non-contiguous-chunk warning would otherwise print once per substep. The
            # filter is message-narrow but process-global by necessity.
            warnings.filterwarnings(
                "ignore",
                message="RNN module weights are not part of single contiguous chunk of memory.*",
                category=UserWarning,
            )

        with warnings.catch_warnings(record=True) as checkpoint_warnings:
            if class_name.startswith("ActuatorNet"):
                network_data = _convert_legacy_checkpoint(network_data, class_name, num_robots * len(spec.joints))
                network_path = _materialize_checkpoint(network_data)
            if class_name == "ActuatorNetLSTM":
                controller = ActuatorControlNeuralLSTM(model_path=network_path)
            elif class_name == "ActuatorNetMLP":
                controller = ActuatorControlNeuralMLP(model_path=network_path)
            else:
                controller = ActuatorControlPD(kp=per_motor(spec.stiffness), kd=per_motor(spec.damping))

        if class_name == "RemotizedPDActuator":
            if not spec.joint_parameter_lookup:
                raise ValueError("RemotizedPDActuator requires joint_parameter_lookup.")
            clamping = [
                ClampingPositionBased(
                    lookup_positions=tuple(row[0] for row in spec.joint_parameter_lookup),
                    lookup_efforts=tuple(row[2] for row in spec.joint_parameter_lookup),
                )
            ]
        elif class_name in {"IdealPDActuator", "DelayedPDActuator"}:
            clamping = [ClampingMaxEffort(per_motor(spec.effort_limit))]
        else:
            clamping = [
                ClampingEffortSpeed(
                    per_motor(spec.saturation_effort),
                    per_motor(spec.velocity_limit),
                    per_motor(spec.effort_limit),
                )
            ]

        delay = None
        # Match Isaac Lab's Newton-native export, which authors max_delay as a fixed deployment delay.
        # See https://github.com/isaac-sim/IsaacLab/blob/develop/source/isaaclab/isaaclab/sim/schemas/schemas_actuators.py#L252-L256
        # Note that old IsaacLab Actuators default is to choose a random delay from min_delay to max_delay.
        # https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab/isaaclab/actuators/actuator_pd.py#L310
        if class_name in {"DelayedDCMotor", "DelayedPDActuator", "RemotizedPDActuator"} and spec.max_delay > 0:
            motor_count = num_robots * len(spec.joints)
            delay_steps = wp.full(motor_count, spec.max_delay, dtype=wp.int32, device=device)
            delay = CommandInterfaceDelay(delay_steps=delay_steps, max_delay=spec.max_delay)

        config = ActuatorConfig(controller=controller, clamping=clamping, delay=delay)
        return [(config, list(spec.joints))]
    finally:
        export_logger.removeFilter(log_export_warning)
        for warning in checkpoint_warnings:
            carb.log_warn(f"[Neural actuator] {warning.category.__name__}: {warning.message}")
        if network_path is not None and os.path.exists(network_path):
            os.unlink(network_path)
