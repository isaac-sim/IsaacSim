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

"""Read external LEAPP ports without loading or executing policy artifacts."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum, IntEnum
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from isaacsim.robot_motion.experimental.motion_generation import SignalKey


def _group_external_ports(
    inputs: Mapping[str, Mapping[str, Any]], outputs: Mapping[str, Mapping[str, Any]]
) -> dict[str, list[dict[str, Mapping[str, Any]]]]:
    """Group external inputs and outputs by joint, spatial, or signal semantics."""
    groups = {name: [{}, {}] for name in ("joints", "sites", "signals")}
    for direction, descriptions in enumerate((inputs, outputs)):
        for key, description in descriptions.items():
            kind = description.get("kind")
            if isinstance(kind, str) and kind.startswith("joint/"):
                group = "joints"
            elif isinstance(kind, str) and kind.startswith("frame/"):
                group = "sites"
            else:
                group = "signals"
            groups[group][direction][key] = description
    return groups


def _read_external_ports(export_path: str | Path) -> tuple[dict[str, Any], dict[str, Any]]:
    """Resolve external pipeline tensor names to their full metadata descriptions.

    Node descriptions correspond to the YAML "models" mapping: each entry describes
    a node's tensor I/O, model artifact, and backend parameters.

    Pseudocode:
        Read the YAML.
        Create empty input and output dictionaries.
        For each direction (inputs, then outputs):
            Read the pipeline's external ports for that direction.
            For each node listed there:
                Look up its description under models.
                Index its tensor descriptions for this direction by tensor name.
                For each tensor name exposed by the pipeline:
                    Find its description in the index.
                    Store it under "node/tensor" in the result.
        Return the input_tensor_descriptions and output_tensor_descriptions dictionaries.

    Only nodes listed in pipeline.inputs or pipeline.outputs are visited; purely
    internal nodes are not visited. For each selected node and direction, all tensor
    descriptions are inspected to build the index, but only tensors explicitly
    exposed by the pipeline are returned, in declaration order.

    Internal connections and feedback belong to LEAPP. Tensor semantics are preserved
    without interpretation. Malformed YAML or references raise ValueError; filesystem
    errors propagate unchanged.
    """
    try:
        import yaml
    except ImportError as error:
        raise ImportError(
            "Reading LEAPP YAML requires PyYAML. In Isaac Sim, enable isaacsim.robot_motion.leapp_deploy."
        ) from error

    with Path(export_path).open(encoding="utf-8") as stream:
        try:
            description = yaml.safe_load(stream)
        except yaml.YAMLError as error:
            raise ValueError(f"Invalid LEAPP YAML in {export_path}.") from error

    # Validate the document structure.
    if not isinstance(description, Mapping):
        raise ValueError("root must be a mapping.")
    node_descriptions = description.get("models")
    if not isinstance(node_descriptions, Mapping):
        raise ValueError("models must be a mapping.")
    pipeline = description.get("pipeline")
    if not isinstance(pipeline, Mapping):
        raise ValueError("pipeline must be a mapping.")

    pipeline_inputs = pipeline.get("inputs")
    if not isinstance(pipeline_inputs, Mapping):
        raise ValueError("pipeline.inputs must be a mapping.")
    pipeline_outputs = pipeline.get("outputs")
    if not isinstance(pipeline_outputs, Mapping):
        raise ValueError("pipeline.outputs must be a mapping.")

    # Resolve the external tensor names for each node to their descriptions.
    input_tensor_descriptions, output_tensor_descriptions = {}, {}
    for direction, pipeline_ports, result in (
        ("input", pipeline_inputs, input_tensor_descriptions),
        ("output", pipeline_outputs, output_tensor_descriptions),
    ):
        io_section = f"{direction}s"
        for node, names in pipeline_ports.items():
            if not isinstance(node, str) or not node.strip() or "/" in node:
                raise ValueError(f"pipeline.{io_section} node must be a non-empty name without '/'.")
            if not isinstance(names, list):
                raise ValueError(f"pipeline.{io_section}.{node} must be a list.")
            node_description = node_descriptions.get(node)
            if not isinstance(node_description, Mapping):
                raise ValueError(f"models.{node} must be a mapping.")
            tensor_descriptions = node_description.get(io_section)
            if not isinstance(tensor_descriptions, list):
                raise ValueError(f"models.{node}.{io_section} must be a list.")
            tensors_by_name = {}
            for item in tensor_descriptions:
                if not isinstance(item, Mapping):
                    raise ValueError(f"models.{node}.{io_section} entry must be a mapping.")
                name = item.get("name")
                if not isinstance(name, str) or not name.strip() or "/" in name:
                    raise ValueError(f"models.{node}.{io_section} tensor name must be a non-empty name without '/'.")
                if name in tensors_by_name:
                    raise ValueError(f"Duplicate tensor description: {node}/{name} ({io_section}).")
                tensors_by_name[name] = item
            for name in names:
                if not isinstance(name, str) or not name.strip() or "/" in name:
                    raise ValueError(f"pipeline.{io_section}.{node} tensor name must be a non-empty name without '/'.")
                key = f"{node}/{name}"
                if key in result:
                    raise ValueError(f"Duplicate external port: {node}/{name} ({io_section}).")
                if name not in tensors_by_name:
                    raise ValueError(f"External port {node}/{name} has no {direction} description.")
                result[key] = tensors_by_name[name]
    return input_tensor_descriptions, output_tensor_descriptions


def _read_is_setpoint(io_section: str, is_setpoint: bool, tensor_key: str) -> bool:
    """Read the input-purpose flag; outputs cannot declare a setpoint."""
    if not isinstance(is_setpoint, bool):
        raise ValueError(f"{tensor_key}: is_setpoint must be a boolean.")
    if io_section == "outputs" and is_setpoint:
        raise ValueError(f"{tensor_key}: outputs cannot be setpoints (is_setpoint=true).")
    return is_setpoint


def _read_tensor_layout(
    tensor_description: Mapping[str, Any],
    required_axes: tuple[str, ...],
    tensor_key: str,
) -> tuple[tuple[int, ...], dict[str, int]]:
    """Read float32 tensor dimensions with required axes and an optional single-system axis.

    Return the shape and dimension index for each axis kind. Element and component
    labels are interpreted by the caller; optional system labels are checked here.
    """
    if tensor_description.get("type") != "tensor" or tensor_description.get("dtype") != "float32":
        raise ValueError(f"{tensor_key}: ports must be float32 tensors.")
    shape = tensor_description.get("shape")
    if (
        not isinstance(shape, list)
        or len(shape) not in (len(required_axes), len(required_axes) + 1)
        or any(type(size) is not int or size <= 0 for size in shape)
    ):
        raise ValueError(
            f"{tensor_key}: expected a positive rank-{len(required_axes)} or rank-{len(required_axes) + 1} shape."
        )
    axes = tensor_description.get("axes")
    if not isinstance(axes, list) or len(axes) != len(shape):
        raise ValueError(f"{tensor_key}: axes must describe every tensor dimension.")
    axis_kinds = [axis.get("kind") if isinstance(axis, Mapping) else None for axis in axes]
    expected_axes = required_axes + (("system",) if len(shape) > len(required_axes) else ())
    if any(axis_kinds.count(kind) != 1 for kind in expected_axes):
        raise ValueError(f"{tensor_key}: expected axes {expected_axes}.")
    axis_indices = {kind: axis_kinds.index(kind) for kind in expected_axes}
    if "system" in axis_indices:
        system_axis = axis_indices["system"]
        if shape[system_axis] != 1:
            raise ValueError(f"{tensor_key}: only one system is supported.")
        system_names = axes[system_axis].get("names")
        if system_names is not None and (
            not isinstance(system_names, list)
            or len(system_names) != 1
            or not isinstance(system_names[0], str)
            or not system_names[0]
        ):
            raise ValueError(f"{tensor_key}: system names must contain one non-empty name.")
    return tuple(shape), axis_indices


class _JointField(IntEnum):
    """Row indices in JointState.data_array and JointState.valid_array."""

    POSITION = 0
    VELOCITY = 1
    EFFORT = 2


class _SpatialField(Enum):
    """SpatialState field names; spatial fields have separate arrays, not joint-style rows."""

    POSITION = "positions"
    ORIENTATION = "orientations"
    LINEAR_VELOCITY = "linear_velocities"
    ANGULAR_VELOCITY = "angular_velocities"
    FORCE = "forces"
    MOMENT = "moments"
    FORCE_POSITION = "force_positions"


@dataclass(frozen=True)
class _JointBinding:
    """Validated mapping from one external tensor to a RobotState joint field.

    Joint names follow exported tensor order. Indices address RobotSpec.joint_space,
    not the compact arrays returned by JointState.positions/velocities/efforts.
    The runtime must check that the required joints have valid values before reading.
    """

    is_setpoint: bool
    field: _JointField
    joint_names: tuple[str, ...]
    joint_indices: tuple[int, ...]
    shape: tuple[int, ...]
    element_axis: int


def _bind_joint_ports(
    input_tensor_descriptions: Mapping[str, Mapping[str, Any]],
    output_tensor_descriptions: Mapping[str, Mapping[str, Any]],
    joint_space: list[str],
) -> dict[str, dict[str, _JointBinding]]:
    """Bind the reader's external ports to joint fields, without moving tensor data.

    Pass RobotSpec.joint_space as joint_space. Return separate input/output mappings
    keyed by node/tensor, preserving declaration order. Inputs use estimated_state
    unless is_setpoint is true; outputs use desired_state.

    Pseudocode:
        For each external input/output tensor returned by _read_external_ports:
            Read whether the input is a setpoint (outputs always target desired state).
            Map the joint quantity to positions, velocities, or efforts.
            Map exported joint names to indices in the robot's joint space.
            Store the setpoint flag, field, joint mapping, and tensor layout under node/tensor.
        Return separate input and output binding dictionaries.

    This produces mapping instructions only; it does not read robot-state values,
    reorder tensor data, run the policy, or apply commands.

    This joint-only importer requires float32 tensors with a named element axis and
    optionally one singleton system axis, in either order. It rejects other kinds,
    missing axis metadata, history/chunks, and multiple systems. Output tensors may
    not command the same joint field twice. Inputs may read overlapping joint fields.
    Spatial metadata is not interpreted. No LEAPP, Torch, or Warp runtime is loaded.
    """

    # Index the robot joint space and map LEAPP quantities to joint fields.
    if not isinstance(joint_space, list) or any(not isinstance(name, str) or not name for name in joint_space):
        raise ValueError("joint_space must be a list of non-empty joint names.")
    if len(set(joint_space)) != len(joint_space):
        raise ValueError("joint_space must not contain duplicate names.")
    joint_index_by_name = {name: index for index, name in enumerate(joint_space)}
    joint_field_by_kind = {
        "joint/position": _JointField.POSITION,
        "joint/velocity": _JointField.VELOCITY,
        "joint/effort": _JointField.EFFORT,
    }
    bindings = {"inputs": {}, "outputs": {}}
    claimed_output_fields = set()
    for io_section, tensor_descriptions in (
        ("inputs", input_tensor_descriptions),
        ("outputs", output_tensor_descriptions),
    ):
        for tensor_key, tensor_description in tensor_descriptions.items():
            kind = tensor_description.get("kind")
            if not isinstance(kind, str) or kind not in joint_field_by_kind:
                raise ValueError(f"{tensor_key}: unsupported joint kind {kind!r}.")

            # Read the setpoint flag and locate the joint dimension.
            is_setpoint = _read_is_setpoint(io_section, tensor_description.get("is_setpoint", False), tensor_key)
            shape, axis_indices = _read_tensor_layout(tensor_description, ("element",), tensor_key)
            element_axis = axis_indices["element"]
            axes = tensor_description["axes"]

            # Preserve exported joint order when looking up robot joint indices.
            joint_names = axes[element_axis].get("names")
            if (
                not isinstance(joint_names, list)
                or len(joint_names) != shape[element_axis]
                or any(not isinstance(name, str) or not name for name in joint_names)
            ):
                raise ValueError(f"{tensor_key}: element names must label every joint.")
            if len(set(joint_names)) != len(joint_names):
                raise ValueError(f"{tensor_key}: duplicate joint names.")
            unknown_joint_names = set(joint_names) - joint_index_by_name.keys()
            if unknown_joint_names:
                raise ValueError(f"{tensor_key}: unknown joints {sorted(unknown_joint_names)}.")
            joint_field = joint_field_by_kind[kind]

            # Each output joint field must have a single writer.
            if io_section == "outputs":
                output_fields = {(joint_field, name) for name in joint_names}
                if claimed_output_fields & output_fields:
                    raise ValueError(f"{tensor_key}: overlapping joint outputs for {joint_field.name.lower()}.")
                claimed_output_fields.update(output_fields)
            bindings[io_section][tensor_key] = _JointBinding(
                is_setpoint=is_setpoint,
                field=joint_field,
                joint_names=tuple(joint_names),
                joint_indices=tuple(joint_index_by_name[name] for name in joint_names),
                shape=tuple(shape),
                element_axis=element_axis,
            )
    return bindings


# Components are ordered as expected by each motion-gen spatial field.
_SPATIAL_FIELDS = {
    "frame/position": ((_SpatialField.POSITION, ("x", "y", "z")),),
    "frame/orientation": ((_SpatialField.ORIENTATION, ("qw", "qx", "qy", "qz")),),
    "frame/linear_velocity": ((_SpatialField.LINEAR_VELOCITY, ("x", "y", "z")),),
    "frame/angular_velocity": ((_SpatialField.ANGULAR_VELOCITY, ("angular_x", "angular_y", "angular_z")),),
    "frame/wrench": ((_SpatialField.FORCE, ("fx", "fy", "fz")), (_SpatialField.MOMENT, ("tx", "ty", "tz"))),
    "frame/force_application_position": ((_SpatialField.FORCE_POSITION, ("x", "y", "z")),),
}
_SPATIAL_FIELDS["frame/pose"] = _SPATIAL_FIELDS["frame/position"] + _SPATIAL_FIELDS["frame/orientation"]
_SPATIAL_FIELDS["frame/twist"] = (
    (_SpatialField.LINEAR_VELOCITY, ("x", "y", "z")),
    (_SpatialField.ANGULAR_VELOCITY, ("angular_x", "angular_y", "angular_z")),
)


def _normalize_lab_spatial_description(description: Mapping[str, Any]) -> Mapping[str, Any]:
    """Add a virtual element axis for single-frame Lab connections, without mutating metadata.

    All state properties use the scene entity name, including root properties.
    Single-frame Lab pose and velocity commands use their command names;
    the runtime supplies the appropriate setpoint under that name.
    Insert the virtual element axis before the component axis, giving
    system/element/component order for the usual batched layout. Lab must
    explicitly label the system axis.
    """
    axes = description.get("axes")
    shape = description.get("shape")
    if not isinstance(axes, list) or not isinstance(shape, list) or len(axes) != len(shape):
        return description
    if any(isinstance(axis, Mapping) and axis.get("kind") == "element" for axis in axes):
        return description
    connection = description.get("isaaclab_connection")
    if not isinstance(connection, str):
        return description
    parts = connection.split(":")
    if len(parts) == 3 and parts[0] == "state" and parts[1] and parts[2]:
        site_name = parts[1]
    elif (
        len(parts) == 2
        and parts[0] == "command"
        and parts[1]
        and description.get("kind") in ("frame/twist", "frame/pose")
    ):
        site_name = parts[1]
    else:
        return description
    axes = list(axes)
    # Insert the singleton element axis immediately before components so the usual
    # [system, component] layout becomes [system, element, component]. If no
    # component axis exists, keep index 0; subsequent layout validation rejects it.
    element_axis = 0
    for index, axis in enumerate(axes):
        if isinstance(axis, Mapping) and axis.get("kind") == "component":
            element_axis = index
            break
    shape = list(shape)
    shape.insert(element_axis, 1)
    axes.insert(element_axis, {"kind": "element", "names": [site_name]})
    return dict(description, shape=shape, axes=axes)


@dataclass(frozen=True)
class _SpatialBinding:
    """Map an external tensor to RobotState.sites without transforming values.

    Site indices address RobotSpec.site_space, not compact valid-field arrays.
    Each field_components entry contains a field enum, state component indices,
    and corresponding tensor component indices. Input packing scatters field values
    to those indices;
    output unpacking gathers from them. Orientations use wxyz order.
    """

    is_setpoint: bool
    site_names: tuple[str, ...]
    site_indices: tuple[int, ...]
    shape: tuple[int, ...]
    element_axis: int | None
    component_axis: int

    # Component indices select only the declared values, in motion-gen field order.
    field_components: tuple[tuple[_SpatialField, tuple[int, ...], tuple[int, ...]], ...]


def _bind_spatial_ports(
    input_tensor_descriptions: Mapping[str, Mapping[str, Any]],
    output_tensor_descriptions: Mapping[str, Mapping[str, Any]],
    site_space: list[str],
) -> dict[str, dict[str, _SpatialBinding]]:
    """Bind spatial-only subsets of _read_external_ports results to site fields.

    Pseudocode:
        For each external spatial input/output tensor:
            Read whether the input is a setpoint (outputs always target desired state).
            Map frame names to indices in the robot's site space.
            Map component labels to the spatial fields and their component order.
            Store the setpoint flag, site mapping, tensor layout, and field component indices.
        Return separate input and output binding dictionaries.

    Require float32 tensors with element and component axes, plus an optional singleton
    system axis, in any order. Single-frame Lab connections may omit the element
    axis. Inputs may select any non-empty component subset; outputs require complete
    quantities. Wrenches use fx/fy/fz/tx/ty/tz labels.
    Unsupported kinds (including accelerations) are rejected.
    Reference and expressed_in metadata, including nested spatial metadata, is ignored;
    callers must supply matching conventions. No frame or evaluation-point conversion
    is performed, and wrench bindings do not invent force application positions.
    """
    if not isinstance(site_space, list) or any(not isinstance(name, str) or not name for name in site_space):
        raise ValueError("site_space must be a list of non-empty site names.")
    if len(set(site_space)) != len(site_space):
        raise ValueError("site_space must not contain duplicate names.")
    site_index_by_name = {name: index for index, name in enumerate(site_space)}
    bindings = {"inputs": {}, "outputs": {}}
    claimed_output_fields = set()
    lab_input_sources = {}
    for io_section, tensor_descriptions in (
        ("inputs", input_tensor_descriptions),
        ("outputs", output_tensor_descriptions),
    ):
        for tensor_key, tensor_description in tensor_descriptions.items():
            kind = tensor_description.get("kind")
            if not isinstance(kind, str) or kind not in _SPATIAL_FIELDS:
                raise ValueError(f"{tensor_key}: unsupported spatial kind {kind!r}.")

            # Read the setpoint flag and locate site/component dimensions in any axis order.
            is_setpoint = _read_is_setpoint(io_section, tensor_description.get("is_setpoint", False), tensor_key)
            original_description = tensor_description
            tensor_description = _normalize_lab_spatial_description(tensor_description)
            implicit_element = tensor_description is not original_description
            shape, axis_indices = _read_tensor_layout(tensor_description, ("element", "component"), tensor_key)
            element_axis, component_axis = axis_indices["element"], axis_indices["component"]
            axes = tensor_description["axes"]
            for axis_kind in ("element", "component"):
                axis_index = axis_indices[axis_kind]
                names = axes[axis_index].get("names")
                if (
                    not isinstance(names, list)
                    or len(names) != shape[axis_index]
                    or any(not isinstance(name, str) or not name for name in names)
                    or len(set(names)) != len(names)
                ):
                    raise ValueError(f"{tensor_key}: {axis_kind} names must uniquely label every entry.")

            # Preserve exported site order and resolve components into motion-gen fields.
            site_names = axes[element_axis]["names"]
            unknown_site_names = set(site_names) - site_index_by_name.keys()
            if unknown_site_names:
                raise ValueError(f"{tensor_key}: unknown sites {sorted(unknown_site_names)}.")
            component_names = axes[component_axis]["names"]
            spatial_fields = _SPATIAL_FIELDS[kind]
            expected_components = {name for _, names in spatial_fields for name in names}
            if (
                len(set(component_names)) != len(component_names)
                or not set(component_names) <= expected_components
                or (io_section == "outputs" and set(component_names) != expected_components)
            ):
                # this restriction now only applies to outputs.
                raise ValueError(
                    f"{tensor_key}: components must be a permutation of {sorted(expected_components)} "
                    "(inputs may select a subset)."
                )
            field_components = []
            for field, names in spatial_fields:
                state_indices = tuple(i for i, name in enumerate(names) if name in component_names)
                tensor_indices = tuple(component_names.index(names[i]) for i in state_indices)
                if state_indices:
                    field_components.append((field, state_indices, tensor_indices))

            # An inferred entity name cannot distinguish two different Lab properties
            # that read the same state component (for example root-link and COM positions).
            # Reusing the same property is safe; estimated and setpoint states are separate.
            if io_section == "inputs" and implicit_element:
                connection = original_description["isaaclab_connection"]
                for site in site_names:
                    for field, state_indices, _ in field_components:
                        for component in state_indices:
                            address = (is_setpoint, site, field, component)
                            previous = lab_input_sources.get(address)
                            if previous is not None and previous[0] != connection:
                                raise ValueError(
                                    f"{tensor_key}: ambiguous Lab spatial inputs: {previous[1]} "
                                    f"({previous[0]}) and {tensor_key} ({connection}) both read "
                                    f"site {site!r}, {field.value}[{component}]. "
                                    "Export distinct, explicitly named elements for different quantities."
                                )
                            lab_input_sources[address] = (connection, tensor_key)

            # Composite outputs also claim their constituent fields, such as pose positions.
            if io_section == "outputs":
                output_fields = {(field, name) for field, _ in spatial_fields for name in site_names}
                if claimed_output_fields & output_fields:
                    raise ValueError(f"{tensor_key}: overlapping spatial outputs.")
                claimed_output_fields.update(output_fields)
            bindings[io_section][tensor_key] = _SpatialBinding(
                is_setpoint=is_setpoint,
                site_names=tuple(site_names),
                site_indices=tuple(site_index_by_name[name] for name in site_names),
                shape=tuple(original_description["shape"]),
                element_axis=None if implicit_element else element_axis,
                # The binding keeps the graph's original shape. Undo the index shift
                # caused by inserting a virtual element axis before the component axis.
                component_axis=component_axis - 1 if implicit_element else component_axis,
                field_components=tuple(field_components),
            )
    return bindings


@dataclass(frozen=True)
class _SignalBinding:
    """Map an external tensor to a named signal without changing its payload layout."""

    is_setpoint: bool
    signal_name: str
    dtype: str
    shape: tuple[int, ...]
    system_axis: int | None


def _bind_signal_ports(
    input_tensor_descriptions: Mapping[str, Any],
    output_tensor_descriptions: Mapping[str, Any],
    signals: Mapping[str, SignalKey],
) -> dict[str, dict[str, _SignalBinding]]:
    """Bind signal-only ports to declarations from RobotSpec.signals.

    Pseudocode:
        For each external tensor returned by _read_external_ports:
            Read whether the input is a setpoint (outputs always target desired state).
            Find the declared signal using the tensor's name.
            Separate an explicit system axis from the signal's payload dimensions.
            Store the setpoint flag, signal name, and exported tensor layout.
        Return separate input and output binding dictionaries.

    Payload dimensions keep their exported order and must match SignalKey.shape.
    Missing axes mean an unbatched payload; a leading singleton is never guessed
    to be a system axis. Signals may use partial/custom axes but not time axes.
    Structured joint/frame kinds belong to their respective binders, even when
    unsupported there. This function performs no value conversion or inference.
    """
    supported_dtypes = {
        "bool",
        "int8",
        "int16",
        "int32",
        "int64",
        "uint8",
        "uint16",
        "uint32",
        "uint64",
        "float16",
        "float32",
        "float64",
    }
    bindings = {"inputs": {}, "outputs": {}}
    claimed_output_signals = set()
    for io_section, tensor_descriptions in (
        ("inputs", input_tensor_descriptions),
        ("outputs", output_tensor_descriptions),
    ):
        for tensor_key, tensor_description in tensor_descriptions.items():
            kind = tensor_description.get("kind")
            if kind is not None and (not isinstance(kind, str) or kind.startswith(("joint/", "frame/"))):
                raise ValueError(f"{tensor_key}: expected a signal kind, got {kind!r}.")
            is_setpoint = _read_is_setpoint(io_section, tensor_description.get("is_setpoint", False), tensor_key)
            signal_name = tensor_description.get("name")
            if not isinstance(signal_name, str) or signal_name not in signals:
                raise ValueError(f"{tensor_key}: unknown signal {signal_name!r}.")
            signal = signals[signal_name]
            dtype = tensor_description.get("dtype")
            if (
                tensor_description.get("type") != "tensor"
                or not isinstance(dtype, str)
                or dtype not in supported_dtypes
            ):
                raise ValueError(f"{tensor_key}: expected a tensor with a supported scalar dtype.")

            # SignalKey normalizes Python aliases to Warp scalar types at construction.
            if signal.name != signal_name or signal.dtype.__name__ != dtype:
                raise ValueError(f"{tensor_key}: signal name/dtype does not match its declaration.")
            shape = tensor_description.get("shape")
            if not isinstance(shape, list) or any(type(size) is not int or size <= 0 for size in shape):
                raise ValueError(f"{tensor_key}: shape must contain positive integer dimensions.")
            axes = tensor_description.get("axes")
            if axes is None:
                axes = [None] * len(shape)
            if not isinstance(axes, list) or len(axes) != len(shape):
                raise ValueError(f"{tensor_key}: axes must match the tensor rank.")
            system_axis = None
            for axis_index, axis in enumerate(axes):
                if axis is None:
                    continue
                if not isinstance(axis, Mapping):
                    raise ValueError(f"{tensor_key}: each axis must be a mapping or null.")
                axis_kind = axis.get("kind")
                if axis_kind is not None and not isinstance(axis_kind, str):
                    raise ValueError(f"{tensor_key}: axis kind must be a string or null.")
                if axis_kind == "time":
                    raise ValueError(f"{tensor_key}: time axes are not supported for signals.")
                names = axis.get("names")
                if names is not None and (
                    not isinstance(names, list)
                    or len(names) != shape[axis_index]
                    or any(not isinstance(name, str) or not name for name in names)
                ):
                    raise ValueError(f"{tensor_key}: axis names must label every entry.")
                if axis_kind == "system":
                    if system_axis is not None or shape[axis_index] != 1:
                        raise ValueError(f"{tensor_key}: at most one singleton system axis is supported.")
                    system_axis = axis_index

            # Only the system dimension is removed; image/component ordering stays intact.
            payload_shape = tuple(size for index, size in enumerate(shape) if index != system_axis)
            if len(payload_shape) > 3 or payload_shape != signal.shape:
                raise ValueError(f"{tensor_key}: payload shape {payload_shape} does not match SignalKey.shape.")
            if io_section == "outputs":
                if signal_name in claimed_output_signals:
                    raise ValueError(f"{tensor_key}: overlapping signal outputs for {signal_name!r}.")
                claimed_output_signals.add(signal_name)
            bindings[io_section][tensor_key] = _SignalBinding(
                is_setpoint=is_setpoint,
                signal_name=signal_name,
                dtype=dtype,
                shape=tuple(shape),
                system_axis=system_axis,
            )
    return bindings
