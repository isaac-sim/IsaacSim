# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Physical-unit controller settings and the active physics timestep."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace


def _nonnegative(value: float) -> float:
    value = float(value)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError("Timing settings must be finite and nonnegative")
    return value


def resolve_control_dt(dt: float | None) -> float:
    """Use an explicit timestep or infer it from the single active physics scene."""
    if dt is None:
        from isaacsim.core.simulation_manager import SimulationManager

        scenes = SimulationManager.get_physics_scenes()
        if len(scenes) != 1:
            raise ValueError("Pass dt explicitly when there is not exactly one physics scene")
        dt = scenes[0].get_dt()
    dt = float(dt)
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError("Control dt must be finite and positive")
    return dt


@dataclass
class IKTiming:
    """IK timing in physical units, independent of rendering and physics rates.

    Args:
        smoothing_time: Target EMA time constant in seconds; zero disables smoothing.
        max_joint_speed: Joint-target rate in radians/s or linear units/s; zero disables the cap.
        response_rate: PINK task-error response rate in inverse seconds.
    """

    smoothing_time: float = 0.0
    max_joint_speed: float = 0.0
    response_rate: float = 40.0

    def __post_init__(self) -> None:
        """Validate physical-unit timing values."""
        self.smoothing_time = _nonnegative(self.smoothing_time)
        self.max_joint_speed = _nonnegative(self.max_joint_speed)
        self.response_rate = _nonnegative(self.response_rate)

    def copy(self) -> IKTiming:
        """Give each solver its own independently tunable timing configuration."""
        return replace(self)

    def retention(self, dt: float | None) -> float:
        """Compute EMA retention over the supplied simulation interval."""
        return math.exp(-resolve_control_dt(dt) / self.smoothing_time) if self.smoothing_time > 0 else 0.0
