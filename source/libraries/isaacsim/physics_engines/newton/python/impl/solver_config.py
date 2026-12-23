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

"""Define solver-specific configuration for the Newton backend.

Plain Python types only; this module does not import Newton itself. Importing
it through the ``ovnewton`` package still imports Newton, because the package
imports its tensor views.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum


class SolverType(str, Enum):
    """Enumerate available Newton solver configuration values."""

    XPBD = "xpbd"
    MUJOCO = "mujoco"
    FEATHERSTONE = "featherstone"


@dataclass
class SolverConfig(ABC):
    """Base configuration shared by Newton solver families.

    This class cannot be constructed. Assign ``XPBDSolverConfig``, ``MuJoCoSolverConfig``, or
    ``FeatherstoneSolverConfig`` to ``NewtonConfig.solver``.
    """

    @property
    @abstractmethod
    def solver_type(self) -> SolverType:
        """Solver family fixed by this configuration class."""


@dataclass
class XPBDSolverConfig(SolverConfig):
    """Configuration for the XPBD solver.

    Args:
        iterations: Requested number of position-correction iterations per substep.
    """

    #: Requested number of position-correction iterations per substep.
    iterations: int = 2

    @property
    def solver_type(self) -> SolverType:
        """Solver family fixed by this configuration class."""
        return SolverType.XPBD


@dataclass
class MuJoCoSolverConfig(SolverConfig):
    """Configuration for the MuJoCo solver.

    Explicit solver-option overrides take precedence over imported model values.
    None defers to the Newton model attribute, such as ``model.mujoco.iterations``
    from USD ``mjc:option:iterations``, and then the solver default.

    Args:
        njmax: Number of constraints per environment (world).
        nconmax: Number of contact points per environment (world). Set to None to inherit the Newton
            collision-pipeline capacity.
        use_mujoco_cpu: Whether to use the pure MuJoCo backend instead of `mujoco_warp`.
        disable_contacts: Whether MuJoCo disables contact computation in MuJoCo.
        update_data_interval: Frequency (in simulation steps) at which to update the MuJoCo Data object from
            the Newton state.
        save_to_mjcf: Optional path that writes the generated MJCF model, or None to skip writing.
        use_mujoco_contacts: Whether to use MuJoCo contact computation on MuJoCo Warp. The pure MuJoCo backend always
            uses MuJoCo contact computation, so the flag is ignored.
        include_sites: If True, Newton shapes marked with ShapeFlags.SITE are exported as MuJoCo sites.
        iterations: Solver iterations, or None to use Newton's model/default value.
        ls_iterations: Line-search iterations, or None to use Newton's model/default value.
        solver: MuJoCo solver name or index, or None to use Newton's model/default value.
        integrator: MuJoCo integrator name or index, or None to use Newton's model/default value.
        cone: Friction cone name or index, or None to use Newton's model/default value.
        impratio: Friction-to-normal constraint impedance ratio, or None to use Newton's model/default value.
    """

    #: Number of constraints per environment (world).
    njmax: int = 1200

    #: Number of contact points per environment (world). Set to None to inherit the Newton collision-pipeline capacity.
    nconmax: int | None = 200

    #: Whether to use the pure MuJoCo backend instead of `mujoco_warp`.
    use_mujoco_cpu: bool = False

    #: Whether MuJoCo disables contact computation in MuJoCo.
    disable_contacts: bool = False

    #: Frequency (in simulation steps) at which to update the MuJoCo Data object from the Newton state.
    update_data_interval: int = 1

    #: Optional path that writes the generated MJCF model, or None to skip writing.
    save_to_mjcf: str | None = None

    #: Whether to use MuJoCo contact computation on MuJoCo Warp. The pure MuJoCo backend always uses MuJoCo contact
    #: computation, so the flag is ignored.
    use_mujoco_contacts: bool = False

    #: If True, Newton shapes marked with ShapeFlags.SITE are exported as MuJoCo sites.
    include_sites: bool = False

    #: Solver iteration override; None preserves Newton's model/default value.
    iterations: int | None = None

    #: Line-search iteration override; None preserves Newton's model/default value.
    ls_iterations: int | None = None

    #: Solver name or index override; None preserves Newton's model/default value.
    solver: str | int | None = None

    #: Integrator name or index override; None preserves Newton's model/default value.
    integrator: str | int | None = None

    #: Friction cone name or index override; None preserves Newton's model/default value.
    cone: str | int | None = None

    #: Friction-to-normal impedance ratio override; None preserves Newton's model/default value.
    impratio: float | None = None

    @property
    def solver_type(self) -> SolverType:
        """Solver family fixed by this configuration class."""
        return SolverType.MUJOCO


@dataclass
class FeatherstoneSolverConfig(SolverConfig):
    """Configuration for the Featherstone solver."""

    @property
    def solver_type(self) -> SolverType:
        """Solver family fixed by this configuration class."""
        return SolverType.FEATHERSTONE
