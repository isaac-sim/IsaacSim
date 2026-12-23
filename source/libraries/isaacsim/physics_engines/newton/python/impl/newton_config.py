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

"""Define configuration dataclasses for the Newton backend.

The configuration uses plain Python types and does not read process-global
settings.
"""

from __future__ import annotations

from collections.abc import Callable
from copy import deepcopy
from dataclasses import dataclass, field
from typing import Any

from isaacsim.physics.registration import EngineConfig

from .collision_config import CollisionConfig
from .solver_config import SolverConfig, XPBDSolverConfig


def _new_engine_config(cls: type[NewtonConfig]) -> NewtonConfig:
    """Create an uninitialized configuration for copying or unpickling.

    Like a plain dataclass, restoring skips the dataclass ``__init__`` and ``__post_init__``, so subclasses with
    required fields stay copyable. Only the native engine-configuration interface is initialized.
    """
    config = cls.__new__(cls)
    EngineConfig.__init__(config)
    return config


@dataclass
class NewtonSolverOutputConfig:
    """Configure optional solver-computed outputs.

    Args:
        contact_forces: Whether to compute forces used by contact tensor queries.
        link_incoming_joint_force: Whether to compute joint wrenches used by incoming-link and projected-DOF-force
            queries.

    """

    #: Compute contact forces. Enabled by default for compatibility.
    contact_forces: bool = True

    #: Compute joint wrenches for incoming-link and projected-DOF-force queries. Disabled by default because it adds
    #: per-step solver work.
    link_incoming_joint_force: bool = False


@dataclass
class NewtonConfig(EngineConfig):
    """Configure the Newton physics backend.

    Solver, device, collision, output, and joint settings apply at initialization.
    Substeps and graph selection can change between physics callbacks.
    Activation and default frequency settings are consumed by carrier applications.
    Subclasses that define ``__post_init__`` must call ``super().__post_init__()`` so the configuration can be
    assigned to ``PhysicsConfig.engine_config``.

    Args:
        num_substeps: Positive number of solver steps per physics callback.
        collision: Collision-pipeline settings applied at initialization.
        use_cuda_graph: Whether to capture and replay supported CPU or CUDA physics steps.
        auto_switch_on_startup: Whether a carrier application should request Newton activation after registration.
        default_steps_per_second: Simulation frequency reported through the registration callbacks.
        solver: Requested solver settings. Defaults to ``XPBDSolverConfig``.
        solver_outputs: Optional solver-computed outputs requested before state creation.
        device: Warp device used while ``ovnewton`` finalizes the Newton model, or None to use Newton's process default.
        joint_limit_ke: Joint-limit stiffness copied onto joints that do not author one. A value of 0 or less keeps
            MuJoCo's default limit constraint.
        joint_limit_kd: Joint-limit damping copied onto joints that do not author one.

    """

    #: Solver steps per physics callback. Must be a positive integer.
    num_substeps: int = field(default=1, kw_only=True)

    #: Collision settings consumed when the model is initialized.
    collision: CollisionConfig = field(default_factory=CollisionConfig, kw_only=True)

    #: Capture CPU or CUDA physics after warm-up; native MuJoCo CPU and periodic state synchronization bypass capture.
    use_cuda_graph: bool = True

    #: Request backend activation when a carrier application honors automatic switching.
    auto_switch_on_startup: bool = True

    #: Simulation frequency reported through the registration callbacks.
    default_steps_per_second: int = 60

    #: Requested solver settings. Solver selection affects stage construction.
    solver: SolverConfig = field(default_factory=XPBDSolverConfig)

    #: Optional solver-computed outputs requested before state creation.
    solver_outputs: NewtonSolverOutputConfig = field(default_factory=NewtonSolverOutputConfig)

    #: Warp device active while ``ovnewton`` builds the Newton model, or None to preserve Newton's process default.
    device: str | None = None

    #: Joint-limit stiffness copied onto joints that do not author one. A value of 0 or less keeps MuJoCo's default
    #: limit constraint.
    joint_limit_ke: float = 1.0e2

    #: Joint-limit damping copied onto joints that do not author one.
    joint_limit_kd: float = 1.0

    def __copy__(self) -> NewtonConfig:
        """Copy configuration fields while sharing nested solver and collision settings."""
        copied = _new_engine_config(type(self))
        copied.__dict__.update(self.__dict__)
        return copied

    def __deepcopy__(self, memo: dict[int, Any]) -> NewtonConfig:
        """Copy configuration fields and nested settings into an independent native configuration."""
        copied = _new_engine_config(type(self))
        memo[id(self)] = copied
        copied.__dict__.update(deepcopy(self.__dict__, memo))
        return copied

    def __reduce__(
        self,
    ) -> tuple[Callable[[type[NewtonConfig]], NewtonConfig], tuple[type[NewtonConfig]], dict[str, Any]]:
        """Pickle configuration fields, which the native base class cannot serialize."""
        return _new_engine_config, (type(self),), self.__dict__

    def __post_init__(self) -> None:
        """Initialize the native engine-configuration interface."""
        super().__init__()

    def create_execution(self, engine: str) -> object:
        """Create a Newton execution that owns its registration until closed.

        Args:
            engine: Engine requested by the physics participant, matched without case sensitivity.

        Returns:
            Execution sharing its registered stage with Newton tensor views.

        Raises:
            ValueError: If the requested engine is not Newton.
            RuntimeError: If the default Newton simulation name is already registered.
        """
        if engine.casefold() != "newton":
            raise ValueError(f"NewtonConfig cannot configure engine {engine!r}; expected 'newton'")
        from .register_simulation import _create_owned_execution

        return _create_owned_execution(self)
