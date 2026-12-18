# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validation errors, verdict, and chart series built from a run's rollouts."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import omni.kit.test
from isaacsim.robot_setup.sysid.ui.results_validation import (
    Channel,
    JointError,
    Verdict,
    build_validation_segments,
    joint_color,
)


def _rollout(simulated_offset: tuple[float, float]) -> SimpleNamespace:
    """Two joints over three samples; the simulation is the recording plus a constant offset per joint."""
    measured = [[0.0, 0.1, 0.2], [1.0, 1.0, 1.0]]
    return SimpleNamespace(
        times=[10.0, 10.5, 11.0],
        measured_positions=measured,
        simulated_positions=[[value + simulated_offset[joint] for value in row] for joint, row in enumerate(measured)],
        measured_velocities=[[0.2, 0.2, 0.2], [0.0, 0.0, 0.0]],
        simulated_velocities=[[0.2, 0.2, 0.2], [0.0, 0.0, 0.0]],
        measured_efforts=[],
        simulated_efforts=[],
    )


def _validation_result(untuned: bool = True) -> SimpleNamespace:
    return SimpleNamespace(
        tuned_validation_rollouts=[_rollout((0.01, 0.2))],
        untuned_validation_rollouts=[_rollout((0.02, 0.1))] if untuned else [],
        tuned_validation_metrics=[SimpleNamespace(name="holdout")],
    )


class ResultsValidationTests(omni.kit.test.AsyncTestCase):
    async def test_per_joint_errors_are_in_degrees_and_compared_to_the_untuned_run(self) -> None:
        segment = build_validation_segments(_validation_result(), ["shoulder", "elbow"])[0]
        self.assertEqual((segment.name, segment.joints), ("holdout", ("shoulder", "elbow")))
        # Efforts were not recorded, so the channel is left out rather than charted empty.
        self.assertEqual(segment.channels, (Channel.POSITION, Channel.VELOCITY))
        self.assertEqual(segment.units[Channel.POSITION], "\u00b0")
        shoulder, elbow = (row.errors[Channel.POSITION] for row in segment.rows)
        self.assertAlmostEqual(shoulder.untuned, math.degrees(0.02))
        self.assertAlmostEqual(shoulder.tuned, math.degrees(0.01))
        self.assertIs(shoulder.verdict, Verdict.IMPROVED)
        self.assertIs(elbow.verdict, Verdict.WORSE)
        self.assertIs(segment.verdict, Verdict.MIXED)
        self.assertIn("1 of 4 joint errors improved", segment.verdict_text())
        self.assertIn("1 got worse", segment.verdict_text())

    async def test_linear_joints_stay_in_meters(self) -> None:
        segment = build_validation_segments(_validation_result(), ["slide", "elbow"], [False, True])[0]
        self.assertEqual(segment.units[Channel.POSITION], "\u00b0 | m")
        self.assertAlmostEqual(segment.rows[0].errors[Channel.POSITION].tuned, 0.01)

    async def test_without_a_baseline_errors_are_reported_but_not_judged(self) -> None:
        segment = build_validation_segments(_validation_result(untuned=False), ["shoulder", "elbow"])[0]
        self.assertIs(segment.verdict, Verdict.NO_BASELINE)
        self.assertIsNone(segment.rows[0].errors[Channel.POSITION].untuned)
        self.assertEqual(segment.chart(Channel.POSITION).legends, ("Measured", "Tuned"))
        self.assertEqual(build_validation_segments(SimpleNamespace(), []), ())

    async def test_chart_series_are_grouped_and_start_at_the_segment(self) -> None:
        segment = build_validation_segments(_validation_result(), ["shoulder", "elbow"])[0]
        chart = segment.chart(Channel.POSITION)
        self.assertEqual(chart.legends, ("Measured", "Untuned", "Tuned"))
        self.assertEqual(chart.reference_count, 2)
        self.assertEqual(len(chart.y_data), 6)
        self.assertEqual(chart.series_labels[0], "Measured (shoulder)")
        self.assertEqual(chart.series_labels[5], "Tuned (elbow)")
        np.testing.assert_allclose(chart.x_data[0], (0.0, 0.5, 1.0))
        np.testing.assert_allclose(chart.y_data[4], np.degrees([0.01, 0.11, 0.21]))
        # A joint keeps its color in every group, in a different shade.
        self.assertEqual(chart.colors[4], joint_color(0))
        self.assertNotEqual(chart.colors[0], chart.colors[4])
        self.assertNotEqual(chart.colors[4], chart.colors[5])

        only_elbow = segment.chart(Channel.POSITION, [1])
        self.assertEqual(only_elbow.joint_labels, ("elbow",))
        self.assertEqual(only_elbow.colors[-1], joint_color(1))
        self.assertIsNone(segment.chart(Channel.EFFORT))

    async def test_a_diverged_rollout_is_reported_not_averaged_away(self) -> None:
        """Non-finite simulated samples make the error infinite; the finite ones alone would look fine."""
        result = _validation_result()
        result.tuned_validation_rollouts[0].simulated_positions[0][2] = float("nan")
        errors = build_validation_segments(result, ["shoulder", "elbow"])[0].rows[0].errors[Channel.POSITION]
        self.assertTrue(math.isinf(errors.tuned))
        self.assertIs(errors.verdict, Verdict.WORSE)
        # Recovering from a diverged baseline is an improvement, and two diverged runs are no change.
        self.assertIs(JointError(untuned=math.inf, tuned=0.5).verdict, Verdict.IMPROVED)
        self.assertIs(JointError(untuned=math.inf, tuned=math.inf).verdict, Verdict.UNCHANGED)
        # An error that is not a number diverged as well; it is never an improvement.
        self.assertIs(JointError(untuned=2.0, tuned=math.nan).verdict, Verdict.WORSE)
        self.assertIs(JointError(untuned=math.nan, tuned=math.nan).verdict, Verdict.UNCHANGED)
        self.assertIs(JointError(untuned=math.nan, tuned=0.5).verdict, Verdict.IMPROVED)

    async def test_a_change_under_one_percent_is_not_a_verdict(self) -> None:
        self.assertIs(JointError(untuned=1.0, tuned=0.995).verdict, Verdict.UNCHANGED)
        self.assertIs(JointError(untuned=0.0, tuned=0.5).verdict, Verdict.NO_BASELINE)
