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

"""Shared parameter preparation used by orchestration and Check diagnostics.

This module owns the existing parameter-space and optimizer-vector calculations.
It does not construct a runtime or depend on the run controller.
"""

from __future__ import annotations

import torch

from ..calibration.parameter_space import ParameterSpace
from ..contracts.actuator_compatibility import resolve_simulation_compatibility
from ..contracts.trajectory import TrajectoryDataset
from ..run_spec import SysIdRunSpec
from ..usd.articulation_utils import collect_robot_link_and_joint_paths, order_joint_paths_for_trajectory
from ..usd.parameter_io import read_parameter_baselines


def build_parameter_space(  # noqa: D103
    spec: SysIdRunSpec,
    stage,  # noqa: ANN001
    trajectory: TrajectoryDataset,
) -> tuple[ParameterSpace, list[str], list[str]]:
    """Build the parameter space for a run and read its baselines from the stage.

    The basic per-joint space is used unless the run spec enables an advanced parameter group (center-of-mass
    offsets, inertia, joint limit scales, per-link mass or command delay).

    Args:
        spec: Run spec that provides the robot prim path, the parameter space flags and the simulation settings.
        stage: USD stage that contains the robot.
        trajectory: Trajectory that defines the joint count and joint order.

    Returns:
        Tuple of (parameter space, link prim paths, joint prim paths ordered to match the trajectory).
    """
    flags = spec.parameters.space
    advanced = any(
        (
            flags.include_com_offsets,
            flags.include_inertia_log_cholesky,
            flags.include_joint_limit_scales,
            flags.include_per_link_mass,
            flags.include_command_delay,
        )
    )
    physics_backend = resolve_simulation_compatibility(spec.simulation).physics_backend
    link_paths, joint_paths = collect_robot_link_and_joint_paths(stage, spec.simulation.robot_prim_path)
    joint_paths = order_joint_paths_for_trajectory(joint_paths, trajectory)
    if not advanced:
        space = ParameterSpace.for_robot(trajectory.num_joints)
        read_parameter_baselines(
            space, stage, link_paths, joint_paths[: trajectory.num_joints], physics_backend=physics_backend
        )
        return space, link_paths, joint_paths

    space = ParameterSpace.for_robot_extended(
        trajectory.num_joints,
        max(1, len(link_paths)),
        include_basic=flags.include_basic,
        include_com_offsets=flags.include_com_offsets,
        include_inertia_log_cholesky=flags.include_inertia_log_cholesky,
        include_joint_limit_scales=flags.include_joint_limit_scales,
        include_per_link_mass=flags.include_per_link_mass,
        include_command_delay=flags.include_command_delay,
    )
    read_parameter_baselines(
        space, stage, link_paths, joint_paths[: trajectory.num_joints], physics_backend=physics_backend
    )
    return space, link_paths, joint_paths


def optimizer_vectors(  # noqa: D103
    spec: SysIdRunSpec,
    *,
    allow_empty: bool = False,
) -> tuple[list, torch.Tensor, torch.Tensor, torch.Tensor]:
    """Convert the selected parameters of a run spec into optimizer entries and bound tensors.

    Args:
        spec: Run spec whose selected parameters are converted.
        allow_empty: Whether to return empty outputs instead of raising when no parameter is selected.

    Returns:
        Tuple of (parameter entries, initial values, lower bounds, upper bounds). The tensors are float32.

    Raises:
        ValueError: If no parameter is selected and ``allow_empty`` is False, if a parameter's minimum is not less
            than its maximum, or if its initial value lies outside its bounds.
    """
    selected = spec.parameters.selected
    if not selected:
        if allow_empty:
            empty = torch.empty(0, dtype=torch.float32)
            return [], empty, empty.clone(), empty.clone()
        raise ValueError("Run spec must select at least one parameter.")
    entries = []
    initials = []
    mins = []
    maxs = []
    for item in selected:
        if item.min >= item.max:
            raise ValueError(f"{item.param_type}: min ({item.min}) must be less than max ({item.max}).")
        if not (item.min <= item.initial <= item.max):
            raise ValueError(f"{item.param_type}: initial ({item.initial}) must be within [{item.min}, {item.max}].")
        entries.append(item.to_entry())
        initials.append(float(item.initial))
        mins.append(float(item.min))
        maxs.append(float(item.max))
    return (
        entries,
        torch.tensor(initials, dtype=torch.float32),
        torch.tensor(mins, dtype=torch.float32),
        torch.tensor(maxs, dtype=torch.float32),
    )
