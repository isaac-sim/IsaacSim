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

"""Recorded trajectory data exchanged between ingest, calibration, and simulation runtimes."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Any

import numpy as np


class TrajectoryCsvError(ValueError):
    """Raised when a trajectory CSV file is missing, malformed, or inconsistent."""


def timestamp_comparison_tolerance(*values: float) -> float:
    """Return a float64-scale tolerance without widening epoch-time windows.

    Args:
        *values: Values used to derive the comparison tolerance.

    Returns:
        Absolute tolerance scaled to float64 resolution near the inputs.
    """
    magnitude = max(
        (abs(float(value)) for value in values if math.isfinite(float(value))),
        default=1.0,
    )
    return max(1e-12, 2.0 * math.ulp(max(1.0, magnitude)))


@dataclass
class TrajectoryDatasetMetadata:
    """Provenance metadata attached to a loaded :class:`TrajectoryDataset`."""

    source_type: str
    source_path: str
    num_samples: int
    num_joints: int
    duration_seconds: float
    column_mapping_path: str | None = None
    topic_mapping_path: str | None = None
    loaded_at: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-ready representation of this metadata.

        Returns:
            Dataclass fields as JSON-compatible values.
        """
        return asdict(self)

    def to_json(self) -> str:
        """Serialize this metadata to formatted JSON text.

        Returns:
            Indented JSON metadata text.
        """
        return json.dumps(self.to_dict(), indent=2)


def build_dataset_metadata(
    *,
    source_type: str,
    source_path: str,
    times: np.ndarray,
    positions: np.ndarray,
    velocities: np.ndarray,
    commands: np.ndarray,
    torques: np.ndarray | None = None,
    end_effector_poses: np.ndarray | None = None,
    contact_forces: np.ndarray | None = None,
    column_mapping_path: str | None = None,
    topic_mapping_path: str | None = None,
    extra: dict[str, Any] | None = None,
) -> TrajectoryDatasetMetadata:
    """Construct lightweight metadata without hashing trajectory contents.

    Args:
        source_type: Loader format used for the trajectory.
        source_path: User-selected dataset path.
        times: Sample timestamps with shape ``(T,)``.
        positions: Joint positions with shape ``(T, N)``.
        velocities: Joint velocities with shape ``(T, N)``.
        commands: Controller commands with shape ``(T, N)``.
        torques: Optional measured joint torques.
        end_effector_poses: Optional measured end-effector poses.
        contact_forces: Optional measured contact forces.
        column_mapping_path: CSV column-map source, when applicable.
        topic_mapping_path: Bag or MCAP topic-map source, when applicable.
        extra: Additional loader-specific provenance.

    Returns:
        Dataset dimensions, duration, source, and mapping metadata.
    """
    duration = float(times[-1] - times[0]) if times.shape[0] >= 2 else 0.0
    return TrajectoryDatasetMetadata(
        source_type=source_type,
        source_path=source_path,
        num_samples=int(times.shape[0]),
        num_joints=int(positions.shape[1]),
        duration_seconds=duration,
        column_mapping_path=column_mapping_path,
        topic_mapping_path=topic_mapping_path,
        extra=extra or {},
    )


@dataclass
class TrajectoryDataset:
    """Recorded joint trajectory for SysId playback and residual computation.

    Attributes:
        times: Shape (T,) time in seconds, strictly increasing.
        positions: Shape (T, N) measured joint positions.
        velocities: Shape (T, N) measured joint velocities.
        commands: Shape (T, N) commanded joint positions (or efforts per user convention).
        num_joints: Number of joints N.
    """

    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    commands: np.ndarray
    metadata: TrajectoryDatasetMetadata | None = None
    torques: np.ndarray | None = None
    end_effector_poses: np.ndarray | None = None
    contact_forces: np.ndarray | None = None
    residual_sample_weights: np.ndarray | None = None
    resampling_diagnostics: list[dict] | None = None

    def __post_init__(self) -> None:
        """Normalize times to a one-dimensional float64 array."""
        self.times = np.asarray(self.times, dtype=np.float64).reshape(-1)

    @property
    def num_joints(self) -> int:
        """Return the number of joints represented by the trajectory."""
        return int(self.positions.shape[1])

    @property
    def duration(self) -> float:
        """Return the trajectory duration in seconds."""
        return float(self.times[-1] - self.times[0])

    def slice_time_window(self, start_time: float, end_time: float) -> TrajectoryDataset:
        """Return a copy restricted to samples with start_time <= t <= end_time.

        Args:
            start_time: Inclusive window start (seconds).
            end_time: Inclusive window end (seconds).

        Returns:
            Sliced trajectory with at least two samples.

        Raises:
            TrajectoryCsvError: If the window is invalid or too short.
        """
        if end_time < start_time:
            raise TrajectoryCsvError(f"end_time ({end_time}) must be >= start_time ({start_time}).")

        # Stay within a couple of float64 representable values at the timestamp
        # magnitude. A relative tolerance would pull neighbouring high-rate
        # samples into epoch-stamped train/validation windows.
        eps = timestamp_comparison_tolerance(start_time, end_time)
        mask = (self.times >= start_time - eps) & (self.times <= end_time + eps)

        if not np.any(mask):
            raise TrajectoryCsvError(
                f"No samples in time window [{start_time}, {end_time}] (data range "
                f"[{self.times[0]}, {self.times[-1]}])."
            )

        times = self.times[mask]

        if times.shape[0] < 2:
            raise TrajectoryCsvError("Time window must contain at least two samples.")

        return TrajectoryDataset(
            times=times.copy(),
            positions=self.positions[mask].copy(),
            velocities=self.velocities[mask].copy(),
            commands=self.commands[mask].copy(),
            metadata=self.metadata,
            torques=self.torques[mask].copy() if self.torques is not None else None,
            end_effector_poses=(self.end_effector_poses[mask].copy() if self.end_effector_poses is not None else None),
            contact_forces=(self.contact_forces[mask].copy() if self.contact_forces is not None else None),
            residual_sample_weights=(
                self.residual_sample_weights[mask].copy() if self.residual_sample_weights is not None else None
            ),
            resampling_diagnostics=list(self.resampling_diagnostics or []),
        )
