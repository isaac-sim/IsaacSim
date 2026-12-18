# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Solver adapter selection for the Newton stage lifecycle."""

from __future__ import annotations

from ..solver_config import NewtonSolverConfig as NewtonSolverConfig
from .base import SolverAdapter
from .kamino import KaminoSolverAdapter
from .mpm import MPMSolverAdapter
from .mujoco import MuJoCoSolverAdapter
from .vbd import VBDSolverAdapter
from .xpbd import XPBDSolverAdapter

__all__ = [
    "SolverAdapter",
    "XPBDSolverAdapter",
    "KaminoSolverAdapter",
    "MuJoCoSolverAdapter",
    "VBDSolverAdapter",
    "MPMSolverAdapter",
]
