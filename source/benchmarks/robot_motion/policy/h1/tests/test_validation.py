# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check walking quality independently of simulation or inference."""

from __future__ import annotations

import unittest

from validation import validate_walking_speed


class TestWalkingSpeed(unittest.TestCase):
    """Reject drift and incorrect speed using completed control-sample times."""

    def test_standing_drift_does_not_count_as_walking(self) -> None:
        ticks = list(range(0, 1100, 4))
        positions = [0.034 * tick / ticks[-1] for tick in ticks]
        with self.assertRaisesRegex(RuntimeError, "track"):
            validate_walking_speed(ticks, positions, 0.005, 0.5)

    def test_stationary_reverse_slow_and_fast_runs_fail(self) -> None:
        ticks = list(range(0, 1100, 4))
        for speed in (0.0, -0.5, 0.1, 0.8):
            with self.subTest(speed=speed), self.assertRaisesRegex(RuntimeError, "track"):
                validate_walking_speed(ticks, [speed * tick * 0.005 for tick in ticks], 0.005, 0.5)

    def test_settled_speed_uses_tick_times_and_ignores_initial_transient(self) -> None:
        for ticks in (list(range(0, 1100, 4)), list(range(101, 1101, 4)), list(range(0, 2200, 8))):
            positions = [0.49 * tick * 0.005 for tick in ticks]
            positions[: len(ticks) // 2] = [-100.0] * (len(ticks) // 2)
            validate_walking_speed(ticks, positions, 0.005, 0.5)

    def test_late_standing_is_not_hidden_by_early_motion(self) -> None:
        ticks = list(range(0, 1100, 4))
        positions = [0.5 * tick * 0.005 for tick in ticks]
        positions[len(ticks) // 2 :] = [positions[len(ticks) // 2]] * (len(ticks) - len(ticks) // 2)
        with self.assertRaisesRegex(RuntimeError, "track"):
            validate_walking_speed(ticks, positions, 0.005, 0.5)

    def test_short_or_zero_time_windows_fail(self) -> None:
        for ticks in ([0], [0, 4], [0, 4, 8], [0, 4, 8, 8]):
            with self.subTest(ticks=ticks), self.assertRaises(RuntimeError):
                validate_walking_speed(ticks, [0.0] * len(ticks), 0.005, 0.5)

    def test_forward_benchmark_requires_positive_finite_command(self) -> None:
        for command in (0.0, -0.5, float("nan"), float("inf")):
            with self.subTest(command=command), self.assertRaises(RuntimeError):
                validate_walking_speed([0, 4, 8, 12], [0.0, 0.01, 0.02, 0.03], 0.005, command)

    def test_nonfinite_settled_speed_fails(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "track"):
            validate_walking_speed([0, 4, 8, 12], [0.0, 0.01, 0.02, float("nan")], 0.005, 0.5)
