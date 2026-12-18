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

"""Base for optimizers that evaluate candidates through one rollout evaluator."""

from __future__ import annotations

from typing import Optional

from ...contracts.env_bridge import SysIdEnvironmentBridge
from ..residual_config import ResidualWeightConfig
from ..residual_engine import WeightedResidualEngine
from ..rollout_evaluator import RolloutEvaluator


class RolloutOptimizerBase:
    """Own the rollout evaluator an optimizer selects candidates with.

    Subclasses own candidate selection and stopping rules and call the evaluator
    for costs. The session uses the same evaluator for post-solve replay and
    analysis, so one runtime and one set of caches serve the whole run. The
    methods here are the run lifecycle of the :class:`Optimizer` protocol.

    Args:
        residual_engine: Optional residual engine handed to the evaluator.
    """

    def __init__(self, residual_engine: Optional[WeightedResidualEngine] = None) -> None:
        self._evaluator = RolloutEvaluator(residual_engine)

    def get_evaluator(self) -> RolloutEvaluator:
        """Return the evaluator shared by optimization and post-run analysis.

        Returns:
            The rollout evaluator that owns caches and runtime state for this optimizer.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> optimizer = CmaEsOptimizer()
            >>> evaluator = optimizer.get_evaluator()
        """
        return self._evaluator

    def set_residual_config(self, config: ResidualWeightConfig) -> None:
        """Configure the residual weighting used by later evaluations.

        Args:
            config: Residual channel and per-sample weights to apply.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> from isaacsim.robot_setup.sysid.calibration.residual_config import ResidualWeightConfig

            >>> optimizer = CmaEsOptimizer()
            >>> optimizer.set_residual_config(ResidualWeightConfig())
        """
        self._evaluator.set_residual_config(config)

    def set_bridge(self, bridge: SysIdEnvironmentBridge) -> None:
        """Attach a simulation backend for rollout evaluation.

        Attaching a different bridge first cleans up the current one. Reattaching
        the current bridge does nothing.

        Args:
            bridge: Simulation environment bridge to attach.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> from isaacsim.robot_setup.sysid.contracts.env_bridge import NullSysIdEnvironmentBridge

            >>> optimizer = CmaEsOptimizer()
            >>> optimizer.set_bridge(NullSysIdEnvironmentBridge())
        """
        self._evaluator.set_bridge(bridge)

    def get_bridge(self) -> SysIdEnvironmentBridge:
        """Return the active simulation backend.

        Returns:
            Active simulation environment bridge, or a null bridge when none is attached.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> optimizer = CmaEsOptimizer()
            >>> bridge = optimizer.get_bridge()
        """
        return self._evaluator.get_bridge()

    def cleanup_bridge(self, remove_clones: bool = True) -> None:
        """Release resources held by the active bridge.

        The bridge is detached and bridge-dependent caches are cleared even when
        bridge cleanup raises.

        Args:
            remove_clones: Whether bridge cleanup also removes cloned environments.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> optimizer = CmaEsOptimizer()
            >>> optimizer.cleanup_bridge(remove_clones=False)
        """
        self._evaluator.cleanup_bridge(remove_clones)

    async def cleanup_bridge_async(self, remove_clones: bool = True) -> None:
        """Release resources held by the active bridge, yielding Kit updates when needed.

        Uses the bridge's asynchronous cleanup when available and falls back to
        synchronous cleanup otherwise.

        Args:
            remove_clones: Whether bridge cleanup also removes cloned environments.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> optimizer = CmaEsOptimizer()
            >>> await optimizer.cleanup_bridge_async(remove_clones=True)
        """
        await self._evaluator.cleanup_bridge_async(remove_clones)

    def request_cancel(self) -> None:
        """Request a graceful stop of the active optimization or replay.

        Also asks the attached bridge to stop when it supports stop requests.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> optimizer = CmaEsOptimizer()
            >>> optimizer.request_cancel()
        """
        self._evaluator.request_cancel()

    def reset_cancel(self) -> None:
        """Clear a prior cancellation request before starting another run.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_setup.sysid.calibration.optimizers.cma_es import CmaEsOptimizer
            >>> optimizer = CmaEsOptimizer()
            >>> optimizer.reset_cancel()
        """
        self._evaluator.reset_cancel()
