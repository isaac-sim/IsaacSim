# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Clipping of chart series to the samples that can be drawn."""

from __future__ import annotations

import numpy as np
import omni.kit.test
from isaacsim.robot_setup.sysid.ui.joint_chart_series import clip_series_to_valid, valid_prefix_length


class ValidPrefixLengthTests(omni.kit.test.AsyncTestCase):
    async def test_clean_series_is_kept_whole(self) -> None:
        self.assertEqual(valid_prefix_length(np.array([0.0, 1.0, 2.0]), np.array([3.0, 4.0, 5.0])), 3)

    async def test_prefix_ends_at_the_first_non_finite_sample(self) -> None:
        self.assertEqual(valid_prefix_length(y_series=np.array([1.0, np.nan, 3.0])), 1)
        self.assertEqual(valid_prefix_length(y_series=np.array([1.0, 2.0, np.inf, 4.0])), 2)
        self.assertEqual(valid_prefix_length(y_series=np.array([np.nan, 2.0])), 0)

    async def test_a_series_that_recovers_keeps_nothing_past_its_first_bad_sample(self) -> None:
        self.assertEqual(valid_prefix_length(y_series=np.array([1.0, 2.0, 1e19, 2.0, 1.0]), limit=100.0), 2)

    async def test_the_limit_bounds_the_values_and_not_the_times(self) -> None:
        times = np.array([0.0, 500.0, 1000.0])
        self.assertEqual(valid_prefix_length(times, np.array([1.0, 2.0, 3.0]), limit=100.0), 3)
        self.assertEqual(valid_prefix_length(times, np.array([1.0, -200.0, 3.0]), limit=100.0), 1)
        # A sample exactly at the limit is still usable.
        self.assertEqual(valid_prefix_length(times, np.array([100.0, -100.0, 100.5]), limit=100.0), 2)

    async def test_a_non_finite_time_ends_the_prefix(self) -> None:
        self.assertEqual(valid_prefix_length(np.array([0.0, np.nan, 2.0]), np.array([1.0, 2.0, 3.0])), 1)

    async def test_the_shorter_array_bounds_the_prefix(self) -> None:
        self.assertEqual(valid_prefix_length(np.array([0.0, 1.0]), np.array([1.0, 2.0, 3.0])), 2)

    async def test_nothing_to_measure_is_an_empty_prefix(self) -> None:
        self.assertEqual(valid_prefix_length(), 0)
        self.assertEqual(valid_prefix_length(np.array([]), np.array([1.0])), 0)


class ClipSeriesToValidTests(omni.kit.test.AsyncTestCase):
    async def test_each_series_is_clipped_on_its_own(self) -> None:
        times = np.array([0.0, 1.0, 2.0])
        xs, ys = clip_series_to_valid([times, times], [np.array([1.0, 2.0, 3.0]), np.array([1.0, np.nan, 3.0])])

        self.assertEqual([x.tolist() for x in xs], [[0.0, 1.0, 2.0], [0.0]])
        self.assertEqual([y.tolist() for y in ys], [[1.0, 2.0, 3.0], [1.0]])

    async def test_limits_apply_per_series(self) -> None:
        times = np.array([0.0, 1.0, 2.0])
        values = np.array([1.0, 50.0, 500.0])

        _xs, ys = clip_series_to_valid([times] * 3, [values] * 3, limits=[None, 100.0])

        # No limit, a limit, and a series past the end of the limits list.
        self.assertEqual([len(y) for y in ys], [3, 2, 3])

    async def test_a_series_without_times_is_still_clipped(self) -> None:
        xs, ys = clip_series_to_valid([], [np.array([1.0, np.inf])])

        self.assertEqual(xs, [])
        self.assertEqual([y.tolist() for y in ys], [[1.0]])
