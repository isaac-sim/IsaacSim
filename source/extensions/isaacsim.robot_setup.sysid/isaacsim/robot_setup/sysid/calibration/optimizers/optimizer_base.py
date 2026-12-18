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

"""Shared optimizer protocol and configuration."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Optional, Protocol, runtime_checkable

import torch

from ...contracts.env_bridge import SysIdEnvironmentBridge
from ...contracts.parameter_types import SysIdParameterEntry
from ...contracts.rollout_result import SysIdRolloutPlotData
from ...contracts.trajectory import TrajectoryDataset
from ...ingest.trajectory_segments import TrajectoryChunk
from ..residual_config import ResidualWeightConfig
from .optimizer_config import OptimizerBackendConfig

if TYPE_CHECKING:
    from ..parameter_space import ParameterSpace
    from ..rollout_evaluator import RolloutEvaluator


@dataclass
class OptimizationIterationStatus:
    """Status reported to the UI after each optimizer iteration."""

    iteration: int
    cost: float
    damping: float
    accepted: bool
    theta: list[float]
    rollout: Optional[SysIdRolloutPlotData] = None


@dataclass
class OptimizerConfig:
    """Solver and trajectory configuration shared by all optimizer backends."""

    trajectory: TrajectoryDataset
    param_entries: list[SysIdParameterEntry]
    theta_initial: torch.Tensor
    theta_min: torch.Tensor
    theta_max: torch.Tensor
    epsilon: float
    damping_initial: float
    max_iterations: int
    max_rollout_steps: int = 300
    use_analytical_jacobian: bool = False
    num_links: int = 1
    residual_weight_config: ResidualWeightConfig | None = None
    backend_config: OptimizerBackendConfig | None = None
    training_segments: list[TrajectoryChunk] | None = None
    # Pre-presolve initial parameters, set only when an analytical presolve seed
    # replaced ``theta_initial``. Backends evaluate it alongside the seed so a
    # poor seed cannot make the solve worse than running without the presolve.
    theta_fallback: torch.Tensor | None = None
    # Immutable values authored by the user/recipe at launch.  This differs
    # from ``theta_initial`` when analytical presolve supplies the optimizer
    # seed, and is the only valid baseline for "untuned" validation.
    theta_authored_initial: torch.Tensor | None = None


@runtime_checkable
class Optimizer(Protocol):
    """Common interface for SysID optimization backends."""

    def get_evaluator(self) -> RolloutEvaluator:
        """Return the evaluator shared by optimization, replay and analysis.

        Returns:
            Rollout evaluator that owns the runtime and evaluation caches.
        """
        ...

    def set_residual_config(self, config: ResidualWeightConfig) -> None:
        """Configure the existing residual weighting used for evaluation."""
        ...

    def set_parameter_space(self, parameter_space: ParameterSpace | None) -> None:
        """Set the parameter space used to keep candidates physically valid.

        Args:
            parameter_space: Parameter space of the run, or None to clear it.
        """
        ...

    def set_bridge(self, bridge: SysIdEnvironmentBridge) -> None:
        """Attach a simulation backend.

        Args:
            bridge: Simulation environment bridge to attach.
        """
        ...

    def get_bridge(self) -> SysIdEnvironmentBridge:
        """Return the active simulation backend.

        Returns:
            Active simulation environment bridge.
        """
        ...

    def cleanup_bridge(self, remove_clones: bool = True) -> None:
        """Release resources held by the active bridge.

        Args:
            remove_clones: Whether bridge cleanup also removes cloned environments.
        """
        ...

    async def cleanup_bridge_async(self, remove_clones: bool = True) -> None:
        """Release resources held by the active bridge, yielding Kit updates when needed.

        Args:
            remove_clones: Whether bridge cleanup also removes cloned environments.
        """
        ...

    def request_cancel(self) -> None:
        """Request graceful stop of the async optimization loop."""
        ...

    def reset_cancel(self) -> None:
        """Clear a prior cancellation request."""
        ...

    async def run_async(
        self,
        config: OptimizerConfig,
        on_iteration: Optional[Callable[[OptimizationIterationStatus], None]] = None,
        on_progress: Optional[Callable[[str, float], None]] = None,
    ) -> OptimizationIterationStatus:
        """Run optimization asynchronously, yielding UI updates between iterations.

        Args:
            config: Optimizer and trajectory configuration.
            on_iteration: Optional iteration callback.
            on_progress: Optional progress callback.

        Returns:
            Final iteration status, including parameters, cost, and convergence state.
        """
        ...
