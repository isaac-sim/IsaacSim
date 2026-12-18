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

"""Transfer values between bound LEAPP tensors and motion-generation states."""

from __future__ import annotations

from collections.abc import Mapping
from typing import TYPE_CHECKING

from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import (
    _JointBinding,
    _SignalBinding,
    _SpatialBinding,
    _SpatialField,
)

if TYPE_CHECKING:
    import torch
    import warp as wp
    from isaacsim.robot_motion.experimental.motion_generation import (
        JointState,
        RobotSpec,
        RobotState,
        SignalKey,
        SpatialState,
    )


def _gather_joint_inputs(
    bindings: Mapping[str, _JointBinding],
    robot_spec: RobotSpec,
    estimated_state: RobotState | None,
    setpoint_state: RobotState | None,
) -> dict[str, torch.Tensor]:
    """Gather valid joint values into independent float32 PyTorch tensors in exported order.

    Pseudocode:
        For each binding, select estimated or setpoint state.
        Gather its joint field in exported joint order.
        Reshape the values to the exported layout and store them by tensor key.

    Pass input bindings built for robot_spec. Full data/valid arrays use the
    same joint-space indices as bindings; compact field properties do not.
    Called before inference on each forward call; bindings are reused across calls.
    Warp storage is viewed through PyTorch on its existing device. Validity checks
    may synchronize the device; joint values never pass through host arrays.
    """
    import warp as wp

    tensors = {}
    for tensor_key, binding in bindings.items():
        # Each port reads from the state selected by its exported is_setpoint flag.
        state = setpoint_state if binding.is_setpoint else estimated_state
        if state is None or state.joints is None:
            state_name = "setpoint_state" if binding.is_setpoint else "estimated_state"
            raise ValueError(f"{tensor_key}: missing {state_name} joint state.")
        if state.robot_spec != robot_spec:
            raise ValueError(f"{tensor_key}: state does not match the bound RobotSpec.")
        row = binding.field
        joint_indices = list(binding.joint_indices)

        # A stored value is usable only when its field/joint entry is marked valid.
        valid = wp.to_torch(state.joints.valid_array)[row, joint_indices]
        if not valid.all():
            missing = [name for name, present in zip(binding.joint_names, valid.tolist()) if not present]
            raise ValueError(f"{tensor_key}: missing {binding.field.name.lower()} values for joints {missing}.")

        # Fancy indexing creates a copy; reshaping adds only singleton system dimensions.
        values = wp.to_torch(state.joints.data_array).detach()[row, joint_indices]
        tensors[tensor_key] = values.reshape(binding.shape)
    return tensors


def _scatter_joint_outputs(
    bindings: Mapping[str, _JointBinding],
    tensors: Mapping[str, torch.Tensor],
    robot_spec: RobotSpec,
) -> JointState | None:
    """Scatter exported float32 tensors into a fresh desired joint state.

    Pseudocode:
        Create empty joint data and validity arrays in robot joint-space order.
        For each binding, place its output values at the bound field/joint indices.
        Mark those entries valid and construct a JointState.

    Pass output bindings built for robot_spec with non-overlapping outputs.
    Called after inference on each forward call; no previous commands are retained.
    Output storage stays on the tensors' device and does not alias inference results.
    Uncommanded fields stay invalid. Extra tensors belong to other output binders
    and are ignored. No joint outputs produces None for RobotState.joints.
    JointState currently reads the validity mask on CPU to cache valid joint names.
    """
    if not bindings:
        return None

    import torch
    import warp as wp
    from isaacsim.robot_motion.experimental.motion_generation.impl.types import JointState

    data = None
    valid = None
    for tensor_key, binding in bindings.items():
        values = tensors.get(tensor_key)
        if not isinstance(values, torch.Tensor) or values.dtype != torch.float32 or values.shape != binding.shape:
            raise ValueError(f"{tensor_key}: expected a float32 PyTorch tensor with shape {binding.shape}.")

        # One joint state has one device; never silently copy between output devices.
        if data is None:
            # Rows are positions/velocities/efforts; columns follow the full joint space.
            data = torch.zeros((3, len(robot_spec.joint_space)), dtype=torch.float32, device=values.device)
            valid = torch.zeros_like(data, dtype=torch.bool)
        elif values.device != data.device:
            raise ValueError(f"{tensor_key}: all joint outputs must share device {data.device}.")
        row = binding.field
        joint_indices = list(binding.joint_indices)

        # Flattening removes only singleton axes, so exported joint order is preserved.
        data[row, joint_indices] = values.detach().reshape(-1)

        # Only joints commanded by this port become valid in this field.
        valid[row, joint_indices] = True

    # Build once after merging all joint ports, preserving invalid entries elsewhere.
    return JointState(
        robot_spec.joint_space,
        wp.from_torch(data),
        wp.from_torch(valid),
    )


# Each spatial field has a full data array and a column in the validity mask.
_SPATIAL_STORAGE = {
    _SpatialField.POSITION: ("position_data", 0),
    _SpatialField.ORIENTATION: ("orientation_data", 1),
    _SpatialField.LINEAR_VELOCITY: ("linear_velocity_data", 2),
    _SpatialField.ANGULAR_VELOCITY: ("angular_velocity_data", 3),
    _SpatialField.FORCE: ("force_data", 4),
    _SpatialField.MOMENT: ("moment_data", 5),
    _SpatialField.FORCE_POSITION: ("force_position_data", 6),
}


def _gather_spatial_inputs(
    bindings: Mapping[str, _SpatialBinding],
    robot_spec: RobotSpec,
    estimated_state: RobotState | None,
    setpoint_state: RobotState | None,
) -> dict[str, torch.Tensor]:
    """Pack required site fields into independent exported float32 tensors.

    Pseudocode:
        Select estimated or setpoint state for each input binding.
        Gather each field in exported site order and place its components.
        Move site/component axes into the exported tensor layout.

    Pass input bindings built for robot_spec. Runs before inference on each forward
    call. Values must already use the policy's frame conventions; no transforms occur.
    """
    import torch
    import warp as wp

    tensors = {}
    for tensor_key, binding in bindings.items():
        state = setpoint_state if binding.is_setpoint else estimated_state
        if state is None or state.sites is None:
            raise ValueError(f"{tensor_key}: missing required spatial state.")
        if state.robot_spec != robot_spec:
            raise ValueError(f"{tensor_key}: state does not match the bound RobotSpec.")
        site_indices = list(binding.site_indices)
        valid = wp.to_torch(state.sites.valid_array)
        values = None
        for field, state_component_indices, component_indices in binding.field_components:
            data_name, valid_column = _SPATIAL_STORAGE[field]
            present = valid[site_indices, valid_column]
            if not present.all():
                missing = [name for name, available in zip(binding.site_names, present.tolist()) if not available]
                raise ValueError(f"{tensor_key}: missing {field.value} for sites {missing}.")

            field_values = wp.to_torch(getattr(state.sites, data_name)).detach()
            if values is None:
                values = torch.empty(
                    (len(site_indices), binding.shape[binding.component_axis]),
                    dtype=torch.float32,
                    device=field_values.device,
                )
            elif field_values.device != values.device:
                raise ValueError(f"{tensor_key}: spatial fields must share device {values.device}.")

            # For xyzw export, canonical wxyz values go to columns (6, 3, 4, 5).
            values[:, list(component_indices)] = field_values[site_indices][:, list(state_component_indices)]

        # Start with site/component axes, then move them around the optional system axis.
        if binding.element_axis is None:
            tensors[tensor_key] = values.reshape(binding.shape).contiguous()
        else:
            canonical = values.reshape(values.shape + (1,) * (len(binding.shape) - 2))
            tensors[tensor_key] = canonical.movedim((0, 1), (binding.element_axis, binding.component_axis)).contiguous()
    return tensors


def _scatter_spatial_outputs(
    bindings: Mapping[str, _SpatialBinding], tensors: Mapping[str, torch.Tensor], robot_spec: RobotSpec
) -> SpatialState | None:
    """Merge output ports into a fresh desired SpatialState after inference.

    Pseudocode:
        Move each tensor into site/component order.
        Split its components into named spatial fields.
        Scatter each field into full site-space storage and mark its entries valid.

    Pass non-overlapping output bindings built for robot_spec. Uncommanded fields
    stay invalid; a wrench does not create force application positions.
    """
    if not bindings:
        return None
    import torch
    import warp as wp
    from isaacsim.robot_motion.experimental.motion_generation.impl.types import SpatialState

    field_data = {}
    valid = None
    for tensor_key, binding in bindings.items():
        values = tensors.get(tensor_key)
        if not isinstance(values, torch.Tensor) or values.dtype != torch.float32 or values.shape != binding.shape:
            raise ValueError(f"{tensor_key}: expected a float32 PyTorch tensor with shape {binding.shape}.")

        # Allocate full site storage on the first output's device, including invalid fields.
        if valid is None:
            valid = torch.zeros((len(robot_spec.site_space), 7), dtype=torch.bool, device=values.device)
            field_data = {
                field: torch.zeros(
                    (len(robot_spec.site_space), 4 if field == _SpatialField.ORIENTATION else 3),
                    dtype=torch.float32,
                    device=values.device,
                )
                for field in _SPATIAL_STORAGE
            }
        elif values.device != valid.device:
            raise ValueError(f"{tensor_key}: all spatial outputs must share device {valid.device}.")
        canonical = values.detach()
        if binding.element_axis is not None:
            canonical = canonical.movedim((binding.element_axis, binding.component_axis), (0, 1))
        canonical = canonical.reshape(len(binding.site_names), binding.shape[binding.component_axis])
        for field, _, component_indices in binding.field_components:
            # Indices select canonical field order, e.g. xyzw tensor to wxyz orientation.
            site_indices = list(binding.site_indices)
            field_data[field][site_indices] = canonical[:, list(component_indices)]
            valid[site_indices, _SPATIAL_STORAGE[field][1]] = True

    # Direct construction preserves device placement and the already-bound site indices.
    # SpatialState still reads the validity mask on CPU when caching valid site names.
    return SpatialState(
        robot_spec.site_space,
        valid_array=wp.from_torch(valid),
        **{_SPATIAL_STORAGE[field][0]: wp.from_torch(data) for field, data in field_data.items()},
    )


def _gather_signal_inputs(
    bindings: Mapping[str, _SignalBinding],
    robot_spec: RobotSpec,
    estimated_state: RobotState | None,
    setpoint_state: RobotState | None,
) -> dict[str, torch.Tensor]:
    """Copy required signals into their exported layouts before each inference call.

    Pseudocode:
        Select estimated or setpoint state and find the declared signal.
        Remove motion-gen's leading robot dimension.
        Insert the exported system dimension, if present, and copy the tensor.

    Pass input bindings built for robot_spec. Payload order, dtype, and device are preserved.
    """
    import torch
    import warp as wp

    tensors = {}
    for tensor_key, binding in bindings.items():
        state = setpoint_state if binding.is_setpoint else estimated_state
        if state is None:
            raise ValueError(f"{tensor_key}: missing required signal state.")
        if state.robot_spec != robot_spec:
            raise ValueError(f"{tensor_key}: state does not match the bound RobotSpec.")
        signal = robot_spec.signals[binding.signal_name]
        values = state.signals.get(signal)
        if values is None:
            raise ValueError(f"{tensor_key}: missing signal {binding.signal_name!r}.")

        # RobotState signals always have a leading singleton robot axis, even scalars.
        # Warp may expose uint16/32/64 as signed Torch views on CUDA; preserve their bits.
        payload = wp.to_torch(values).detach().view(getattr(torch, binding.dtype)).reshape(signal.shape)
        if binding.system_axis is not None:
            payload = payload.unsqueeze(binding.system_axis)
        tensors[tensor_key] = payload.clone().contiguous()
    return tensors


def _scatter_signal_outputs(
    bindings: Mapping[str, _SignalBinding], tensors: Mapping[str, torch.Tensor], robot_spec: RobotSpec
) -> dict[SignalKey, wp.array]:
    """Build independent desired signal arrays after each inference call.

    Pseudocode:
        Find each output tensor and its declared SignalKey.
        Replace the exported system axis with motion-gen's leading robot axis.
        Store an independent Warp array on the output device under that SignalKey.

    Pass non-overlapping output bindings built for robot_spec. Extra tensors are
    ignored; no outputs returns an empty dictionary for RobotState.signals.
    """
    if not bindings:
        return {}
    import torch
    import warp as wp

    signals = {}
    for tensor_key, binding in bindings.items():
        values = tensors.get(tensor_key)
        if (
            not isinstance(values, torch.Tensor)
            or values.dtype != getattr(torch, binding.dtype)
            or values.shape != binding.shape
        ):
            raise ValueError(f"{tensor_key}: expected a {binding.dtype} PyTorch tensor with shape {binding.shape}.")
        signal = robot_spec.signals[binding.signal_name]

        # The removed system axis is singleton, so reshaping cannot change payload order.
        payload = values.detach().reshape((1, *signal.shape)).clone().contiguous()

        # Warp 1.16 accepts wider unsigned integers through same-width signed views.
        if binding.dtype in ("uint16", "uint32", "uint64"):
            payload = payload.view(getattr(torch, binding.dtype.replace("uint", "int")))
        signals[signal] = wp.from_torch(payload, dtype=signal.dtype)
    return signals
