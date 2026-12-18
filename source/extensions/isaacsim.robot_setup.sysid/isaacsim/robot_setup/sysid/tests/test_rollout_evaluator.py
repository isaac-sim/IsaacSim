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

# ruff: noqa: D101, D102

"""Shared evaluation ownership across solve and replay."""

from __future__ import annotations

import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import omni.kit.test
import torch

from ..calibration.optimizers import create_optimizer
from ..calibration.optimizers.cma_es import CmaEsOptimizer
from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus
from ..calibration.optimizers.optimizer_config import OptimizerBackend
from ..calibration.rollout_evaluator import RolloutEvaluator, tensor_to_joint_series
from ..host.session import RunState, SysIdRunSession
from .test_optimizer_backends import _config, _patched_kit_app, _ThetaBridge


class _SolvedOptimizer(CmaEsOptimizer):
    """A built-in optimizer whose solve returns immediately with an accepted candidate."""

    async def run_async(self, config, on_iteration=None, on_progress=None):
        return OptimizationIterationStatus(iteration=1, cost=0.25, damping=0.1, accepted=True, theta=[0.2])


class RolloutEvaluatorTests(omni.kit.test.AsyncTestCase):
    async def test_optimizer_and_analysis_share_evaluation_and_cleanup(self) -> None:
        optimizer = CmaEsOptimizer()
        bridge = _ThetaBridge()
        bridge.cleanup = Mock()
        optimizer.set_bridge(bridge)
        evaluator = optimizer.get_evaluator()
        self.assertIsInstance(evaluator, RolloutEvaluator)
        self.assertIs(evaluator, optimizer.get_evaluator())
        self.assertIs(evaluator.get_bridge(), bridge)
        config = _config()
        theta = torch.tensor([[0.2], [0.6]])
        with _patched_kit_app():
            solve_costs, solve_residuals, _ = await evaluator.compute_costs_for_theta_batch(config, theta)
            replay_costs, replay_residuals, _ = await evaluator.compute_costs_for_theta_batch(config, theta)
        torch.testing.assert_close(solve_costs, replay_costs, rtol=0, atol=0)
        torch.testing.assert_close(solve_residuals, replay_residuals, rtol=0, atol=0)
        self.assertEqual(bridge.set_trajectory_calls, 1)
        self.assertFalse(evaluator.cancel_requested)
        optimizer.request_cancel()
        self.assertTrue(evaluator.cancel_requested)
        with self.assertRaises(asyncio.CancelledError):
            evaluator.raise_if_cancelled()
        optimizer.reset_cancel()
        evaluator.raise_if_cancelled()
        await optimizer.cleanup_bridge_async(remove_clones=False)
        bridge.cleanup.assert_called_once_with(remove_clones=False)
        self.assertIsNot(evaluator.get_bridge(), bridge)

    async def test_joint_series_are_listed_per_joint(self) -> None:
        self.assertEqual(tensor_to_joint_series(torch.tensor([[1.0, 2.0], [3.0, 4.0]])), [[1.0, 3.0], [2.0, 4.0]])

    async def test_optimizers_do_not_duplicate_the_evaluation_api(self) -> None:
        """Evaluation has one home, so an optimizer cannot shadow what replay and analysis call."""
        evaluation_api = (
            "compute_costs_for_theta_batch",
            "compute_segmented_costs_and_backward",
            "evaluate_validation_chunks",
            "evaluate_validation_chunks_with_rollouts",
            "evaluate_validation_parameter_sets_with_rollouts",
            "evaluate_validation_chunk",
            "evaluate_validation_chunk_with_rollout",
            "trajectory_tensors",
            "get_evaluation_provider",
        )
        for backend in OptimizerBackend:
            if backend is OptimizerBackend.AUTO:
                continue
            with self.subTest(backend=backend.value):
                optimizer = create_optimizer(backend)
                self.assertIsInstance(optimizer.get_evaluator(), RolloutEvaluator)
                self.assertEqual([name for name in evaluation_api if hasattr(optimizer, name)], [])

    async def test_session_replays_through_the_optimizer_evaluator(self) -> None:
        optimizer = _SolvedOptimizer()
        paired = AsyncMock(return_value=[[], []])
        optimizer.get_evaluator().evaluate_validation_parameter_sets_with_rollouts = paired
        optimizer.cleanup_bridge_async = AsyncMock()
        config = _config()
        chunk = object()
        prepared = SimpleNamespace(
            config=config, optimizer=optimizer, stage=None, validation_chunks=[chunk], train_chunks=[]
        )
        session = SysIdRunSession(
            prepared, apply_params_to_usd=False, write_usd_provenance=False, compute_parameter_confidence=False
        )
        result = await session.run_async()
        paired.assert_awaited_once()
        self.assertEqual(paired.await_args.args[1], [chunk])
        self.assertEqual(paired.await_args.args[2][1], [0.2])
        self.assertFalse(result.cancelled)
        self.assertEqual(session.state, RunState.DONE)
        optimizer.cleanup_bridge_async.assert_awaited_once()
