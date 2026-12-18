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


"""CSV loader for real-world joint telemetry used in system identification."""

from __future__ import annotations

import numpy as np

from ..contracts.trajectory import TrajectoryDataset, build_dataset_metadata
from .trajectory_csv_core import (
    infer_telemetry_layout_from_columns,
    load_csv_with_header,
    validate_strictly_increasing_times,
)

__all__ = ["load_sysid_trajectory_csv"]


def load_sysid_trajectory_csv(filepath: str) -> TrajectoryDataset:
    """Load a comma-separated telemetry file for system identification.

    Supported layouts (after ``time``):

    - Full: ``q1..qN, dq1..dqN, cmd1..cmdN`` (1 + 3*N columns)
    - Positions + velocities: ``q1..qN, dq1..dqN`` (1 + 2*N; commands use positions)
    - Positions only: ``q1..qN`` (1 + N; velocities derived, commands use positions)

    Column count and optional header row (``q1``, ``dq1``, ``cmd1``, ...) determine N.

    Args:
        filepath: Path to the CSV file.

    Returns:
        Parsed :class:`TrajectoryDataset`. ``num_joints`` is inferred from column count.

    Raises:
        TrajectoryCsvError: If the file cannot be read or column counts are wrong.
    """
    data, header_names = load_csv_with_header(filepath)
    num_joints, layout = infer_telemetry_layout_from_columns(data, header_names)

    times = data[:, 0].astype(np.float64)
    validate_strictly_increasing_times(times)

    n = num_joints
    positions = data[:, 1 : 1 + n].astype(np.float64)

    if layout == "full":
        velocities = data[:, 1 + n : 1 + 2 * n].astype(np.float64)
        commands = data[:, 1 + 2 * n : 1 + 3 * n].astype(np.float64)
    elif layout == "pos_vel":
        velocities = data[:, 1 + n : 1 + 2 * n].astype(np.float64)
        commands = positions.copy()
    else:
        commands = positions.copy()
        velocities = np.zeros_like(positions)
        if times.shape[0] >= 2:
            dt = np.diff(times)
            velocities[1:] = np.diff(positions, axis=0) / dt[:, np.newaxis]
            velocities[0] = velocities[1]

    return TrajectoryDataset(
        times=times,
        positions=positions,
        velocities=velocities,
        commands=commands,
        metadata=build_dataset_metadata(
            source_type="csv",
            source_path=filepath,
            times=times,
            positions=positions,
            velocities=velocities,
            commands=commands,
        ),
    )
