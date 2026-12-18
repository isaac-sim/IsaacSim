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

# ruff: noqa: ANN201, ANN202, D101, D102

"""Tests for multi-chunk analytical presolve inputs and the acceleration override."""

from __future__ import annotations

from unittest.mock import patch

import numpy as np
import omni.kit.test

from ..calibration.optimizers.optimizer_config import OptimizerBackendConfig
from ..calibration.regressor import finite_difference_acceleration
from ..contracts.trajectory import TrajectoryDataset
from ..host.check_report import stack_presolve_training_data
from ..host.controller import _apply_multichunk_jacobian_policy
from ..ingest.trajectory_segments import TelemetryChunkRunSpec, TrajectoryChunk


def _chunk(name: str, t0: float, steps: int, num_dof: int = 2, *, offset: float = 0.0, torques: bool = True):
    times = t0 + np.arange(steps) * 0.02
    q = offset + np.sin(times)[:, np.newaxis] * np.ones((1, num_dof))
    qd = np.cos(times)[:, np.newaxis] * np.ones((1, num_dof))
    trajectory = TrajectoryDataset(
        times=times,
        positions=q,
        velocities=qd,
        commands=q.copy(),
        torques=q.copy() if torques else None,
    )
    return TrajectoryChunk(
        spec=TelemetryChunkRunSpec(name=name, start=float(times[0]), end=float(times[-1])),
        trajectory=trajectory,
        sample_count=steps,
        duration_seconds=float(times[-1] - times[0]),
    )


class TestPresolveTrainingInputs(omni.kit.test.AsyncTestCase):
    async def test_boundary_accelerations_are_per_chunk(self):
        # A large positional jump between chunks: naive concatenated finite
        # differences would smear the discontinuity into the boundary rows.
        chunk_a = _chunk("a", 0.0, 40)
        chunk_b = _chunk("b", 10.0, 40, offset=2.5)
        stitched, accelerations, steps = stack_presolve_training_data(
            chunk_a.trajectory, [chunk_a, chunk_b], max_steps_per_chunk=100
        )

        self.assertEqual(steps, 80)
        self.assertEqual(stitched.positions.shape, (80, 2))
        self.assertIsNotNone(stitched.torques)
        self.assertIsNotNone(accelerations)

        expected_a = finite_difference_acceleration(
            np.asarray(chunk_a.trajectory.times), np.asarray(chunk_a.trajectory.velocities)
        )
        expected_b = finite_difference_acceleration(
            np.asarray(chunk_b.trajectory.times), np.asarray(chunk_b.trajectory.velocities)
        )
        np.testing.assert_allclose(accelerations[:40], expected_a)
        np.testing.assert_allclose(accelerations[40:], expected_b)

        contaminated = finite_difference_acceleration(np.asarray(stitched.times), np.asarray(stitched.velocities))
        # Sanity: the naive concatenated estimate differs at the first row of the
        # second chunk, so the per-chunk computation is load-bearing rather than vacuous.
        self.assertFalse(np.allclose(contaminated[40], expected_b[0]))

    async def test_chunk_step_cap_and_missing_torques(self):
        chunk_a = _chunk("a", 0.0, 60)
        chunk_b = _chunk("b", 10.0, 60, torques=False)
        stitched, accelerations, steps = stack_presolve_training_data(
            chunk_a.trajectory, [chunk_a, chunk_b], max_steps_per_chunk=50
        )
        self.assertEqual(steps, 100)
        self.assertEqual(accelerations.shape, (100, 2))
        self.assertIsNone(stitched.torques)

    async def test_single_chunk_is_capped_and_differenced_like_any_other(self):
        chunk = _chunk("only", 5.0, 60)
        stitched, accelerations, steps = stack_presolve_training_data(chunk.trajectory, [chunk], max_steps_per_chunk=50)
        self.assertEqual(steps, 50)
        self.assertEqual(stitched.positions.shape, (50, 2))
        np.testing.assert_allclose(stitched.times, np.arange(50) * 0.02, atol=1e-12)
        np.testing.assert_allclose(
            accelerations,
            finite_difference_acceleration(
                np.asarray(chunk.trajectory.times[:50]), np.asarray(chunk.trajectory.velocities[:50])
            ),
        )

    async def test_rollout_sample_weights_are_applied_to_each_chunk(self):
        """The weights have one value per rollout sample, so each stacked chunk gets its own copy."""
        first = _chunk("a", 0.0, 30)
        second = _chunk("b", 5.0, 30)
        weights = np.linspace(0.5, 1.5, 30)

        stitched, _accelerations, steps = stack_presolve_training_data(
            first.trajectory, [first, second], max_steps_per_chunk=50, sample_weights=weights
        )

        self.assertEqual(steps, 60)
        np.testing.assert_allclose(stitched.residual_sample_weights, np.concatenate([weights, weights]))
        # A list that does not fit a chunk is refused instead of being applied to the wrong samples.
        with self.assertRaisesRegex(ValueError, "exactly 30 values"):
            stack_presolve_training_data(
                first.trajectory, [first, second], max_steps_per_chunk=50, sample_weights=np.ones(60)
            )

    async def test_without_chunks_the_trajectory_passes_through(self):
        chunk = _chunk("only", 0.0, 60)
        stitched, accelerations, steps = stack_presolve_training_data(chunk.trajectory, [], max_steps_per_chunk=50)
        self.assertIs(stitched, chunk.trajectory)
        self.assertIsNone(accelerations)
        self.assertEqual(steps, 50)


class TestPresolveBackendGate(omni.kit.test.AsyncTestCase):
    async def test_multichunk_analytical_jacobian_downgrade_is_reported(self):
        config = OptimizerBackendConfig(use_analytical_jacobian=True)

        with patch("carb.log_warn") as log_warn:
            _apply_multichunk_jacobian_policy(config, chunk_count=2)

        self.assertFalse(config.use_analytical_jacobian)
        log_warn.assert_called_once_with(
            "SysId: analytical_jacobian disabled for multi-chunk training; falling back to numerical LM."
        )
