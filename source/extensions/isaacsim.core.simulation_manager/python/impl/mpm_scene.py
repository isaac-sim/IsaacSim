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

"""MPM physics scene wrapper."""

from __future__ import annotations

import math

from pxr import Usd

from .newton_solver import switch_newton_solver
from .physics_scene import PhysicsScene


class NewtonMPMScene(PhysicsScene):
    """Select implicit MPM on a Kit physics scene.

    Args:
        prim: PhysicsScene prim or path in the current stage.
    """

    def __init__(self, prim: str | Usd.Prim) -> None:
        super().__init__(prim)
        switch_newton_solver("mpm", self._prim)

    def get_voxel_size(self) -> float:
        """Return the voxel size in stage units, or -inf for the solver default.

        Returns:
            Voxel size in stage units; negative infinity selects the solver default.
        """
        return self._prim.GetAttribute("newton:mpm:voxelSize").Get()

    def set_voxel_size(self, value: float) -> None:
        """Set the grid voxel size in stage units to a finite positive value.

        Args:
            value: Size of the grid voxel (0, inf)

        Raises:
            ValueError: If the value is not positive
        """
        if not math.isfinite(value) or value <= 0:
            raise ValueError("voxel_size must be finite and positive")
        self._prim.GetAttribute("newton:mpm:voxelSize").Set(float(value))

    def get_newton_solver_type(self) -> str:
        """Return the solver identifier.

        Returns:
            The solver identifier.
        """
        return "mpm"
