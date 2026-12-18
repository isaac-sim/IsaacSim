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

"""Authored link and joint physical properties exchanged between calibration and USD I/O."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class LinkUsdSnapshot:
    """PhysX/USD link properties relevant to system identification."""

    path: str
    mass: float
    com_offset: np.ndarray
    diagonal_inertia: np.ndarray
    contact_offset: float
    principal_axes_quat: np.ndarray | None = None
    inertia_matrix: np.ndarray | None = None


@dataclass(frozen=True)
class JointUsdSnapshot:
    """Joint drive, friction, and limit snapshot from USD."""

    path: str
    lower_limit: float
    upper_limit: float
    is_angular: bool
    friction: float = 0.0
    static_friction: float = 0.0
    dynamic_friction: float = 0.0
    viscous_friction: float = 0.0
    stiffness: float = 0.0
    damping: float = 0.0
    armature: float = 0.0
    max_force: float = float("inf")
    dof_index: int = -1
    uses_newton_friction: bool = False
    # Always False: drive damping is read from and written to the drive attribute on every backend,
    # because Newton applies ``newton:damping`` as passive damping on top of the drive gain.
    uses_newton_damping: bool = False
    uses_newton_armature: bool = False
