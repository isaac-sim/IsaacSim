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

"""Infer the smallest motion-generation interface needed by an exported policy."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING

from isaacsim.robot_motion.leapp_deploy.impl.leapp_binding import (
    _bind_joint_ports,
    _bind_signal_ports,
    _bind_spatial_ports,
    _group_external_ports,
    _normalize_lab_spatial_description,
    _read_external_ports,
)

if TYPE_CHECKING:
    from isaacsim.robot_motion.experimental.motion_generation import RobotSpec


def create_minimal_robot_spec(export_path: str | Path) -> RobotSpec:
    """Create a RobotSpec from a LEAPP YAML's external inputs and outputs.

    Joint and site names follow first appearance: inputs, then outputs. Signals use
    tensor names, scalar dtypes, and payload shapes with any explicit system axis
    removed. Internal ports, feedback, reference, and expressed_in do not add entries.
    This reads metadata only; it does not load models or create state values.

    Args:
        export_path: Path to the exported LEAPP YAML.

    Returns:
        A minimal spec suitable for creating test states and a LeappController.
        Its ordering need not match the full robot's joint or site ordering.

    Raises:
        OSError: If the YAML file cannot be read.
        ImportError: If a required dependency is unavailable.
        ValueError: If metadata is incomplete, unsupported, or inconsistent with
            the controller's binding requirements, including conflicting signal declarations.

    Example:

        .. code-block:: python

            from isaacsim.robot_motion.leapp_deploy import create_minimal_robot_spec

            spec = create_minimal_robot_spec("policy/policy.yaml")
            print(spec.joint_space)
            print(spec.site_space)
            print(spec.signals)
    """
    import warp as wp
    from isaacsim.robot_motion.experimental.motion_generation.impl.types import RobotSpec, SignalKey

    inputs, outputs = _read_external_ports(export_path)
    groups = _group_external_ports(inputs, outputs)
    joint_names, site_names, signals = {}, {}, {}
    for group, directions in groups.items():
        for descriptions in directions:
            for tensor_key, description in descriptions.items():
                shape = description.get("shape")
                if not isinstance(shape, list) or any(type(size) is not int or size <= 0 for size in shape):
                    raise ValueError(f"{tensor_key}: shape must contain positive integer dimensions.")
                axes = description.get("axes")
                if axes is None:
                    axes = [None] * len(shape)
                if not isinstance(axes, list) or len(axes) != len(shape):
                    raise ValueError(f"{tensor_key}: axes must match the tensor rank.")
                if any(axis is not None and not isinstance(axis, Mapping) for axis in axes):
                    raise ValueError(f"{tensor_key}: each axis must be a mapping or null.")

                # Gather structured element names once, preserving their first-seen order.
                if group in ("joints", "sites"):
                    if group == "sites":
                        axes = _normalize_lab_spatial_description(description).get("axes") or axes
                    elements = [axis for axis in axes if axis is not None and axis.get("kind") == "element"]
                    if len(elements) != 1:
                        raise ValueError(f"{tensor_key}: expected one element axis with explicit names.")
                    names = elements[0].get("names")
                    if not isinstance(names, list) or any(not isinstance(name, str) or not name for name in names):
                        raise ValueError(f"{tensor_key}: element names must be non-empty strings.")
                    space = joint_names if group == "joints" else site_names
                    space.update(dict.fromkeys(names))
                else:
                    # Only an explicitly annotated system dimension is excluded from a signal payload.
                    payload_shape = tuple(
                        size for size, axis in zip(shape, axes) if axis is None or axis.get("kind") != "system"
                    )
                    dtype = description.get("dtype")
                    try:
                        signal = SignalKey(
                            description["name"],
                            getattr(wp, dtype, None) if isinstance(dtype, str) else None,
                            payload_shape,
                        )
                    except ValueError as error:
                        raise ValueError(f"{tensor_key}: {error}") from error
                    if signal.name in signals and signals[signal.name] != signal:
                        raise ValueError(f"{tensor_key}: conflicting signal declaration for {signal.name!r}.")
                    signals[signal.name] = signal

    # Apply the same support and ambiguity checks used by the controller, without loading inference.
    spec = RobotSpec(joint_space=list(joint_names), site_space=list(site_names), signals=list(signals.values()))
    _bind_joint_ports(*groups["joints"], spec.joint_space)
    _bind_spatial_ports(*groups["sites"], spec.site_space)
    _bind_signal_ports(*groups["signals"], spec.signals)
    return spec
