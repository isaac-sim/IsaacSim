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

"""Verify bounded comparison outcomes independently of any physics backend."""

from __future__ import annotations

import csv
import json
import math
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from functools import partialmethod
from pathlib import Path
from tempfile import TemporaryDirectory

import omni.kit.test
from isaacsim.robot_motion.controllers.tuning import (
    GainCandidate,
    JointSample,
    compare_gains,
)


class Trial:
    """Deterministic adapter with independently calculable tracking error.

    Args:
        candidate: Requested parameters.
        fault: Contract violation to inject.
    """

    joint_names = ("slider",)
    position_units = ("m",)
    initial_positions = (0.0,)
    initial_velocities = (0.0,)
    metadata = {"asset": "fixture", "solver": "deterministic"}

    def __init__(self, candidate: GainCandidate, fault: str | None = None) -> None:
        self.candidate = candidate
        self.fault = fault
        self.count = 0

    def read_parameters(self) -> Mapping[str, float]:
        """Return active parameters, optionally simulating a rejected gain write.

        Returns:
            Active or deliberately incorrect parameters.
        """
        return {"damping": -1} if self.fault == "readback" else self.candidate.parameters

    def step(self) -> JointSample:
        """Return one measured advance, optionally violating its contract.

        Returns:
            Fixture sample or injected invalid measurement.
        """
        self.count += 1
        time = 0.0 if self.fault == "initialization" else self.count * 0.1
        position = 1.0 if self.fault == "bound" else 0.01 * self.count
        velocity = math.nan if self.fault == "nonfinite" else 0.2
        return JointSample(time, [position], [velocity], [0.1])


def run_comparison(tmp_path: Path, fault: str | None = None) -> tuple[dict, list[str]]:
    """Run two fixtures and retain cleanup events.

    Args:
        tmp_path: Artifact directory.
        fault: Contract violation to inject.

    Returns:
        Report and ordered cleanup events.
    """
    closed = []

    @contextmanager
    def factory(candidate: GainCandidate) -> Iterator[Trial]:
        """Release trial resources even when validation fails.

        Args:
            candidate: Requested parameters.

        Yields:
            Deterministic trial adapter.

        Raises:
            RuntimeError: Injected cleanup failure.
        """
        try:
            yield Trial(candidate, fault)
        finally:
            closed.append(candidate.name)
            if fault == "cleanup":
                raise RuntimeError("cleanup failed")

    report = compare_gains(
        [GainCandidate("low", {"damping": 1}), GainCandidate("high", {"damping": 2})],
        factory,
        tmp_path,
        steps=3,
        timestep=0.1,
        max_displacement=0.3,
    )
    return report, closed


class TestTuning(omni.kit.test.AsyncTestCase):

    def test_saved_metrics_match_raw_samples(self) -> None:
        """Recompute the expected RMS and displacement independently from CSV."""
        tmp_path = Path(self.enterContext(TemporaryDirectory()))
        report, closed = run_comparison(tmp_path)
        self.assertTrue(report["complete"] and closed == ["low", "high"])
        self.assertEqual(json.loads((tmp_path / "metrics.json").read_text()), report)
        with (tmp_path / "samples.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 6)
        for trial in report["trials"]:
            samples = [row for row in rows if row["trial"] == trial["trial"]]
            self.assertEqual([int(row["step"]) for row in samples], [1, 2, 3])
            self.assertTrue(math.isclose(trial["metrics"]["slider"]["rms_error"], 0.1, rel_tol=1e-6, abs_tol=1e-12))
            self.assertTrue(
                math.isclose(trial["metrics"]["slider"]["max_displacement"], 0.03, rel_tol=1e-6, abs_tol=1e-12)
            )
            self.assertTrue(trial["cleanup_completed"])

    def _check_invalid_trial_cannot_win(self, fault: str) -> None:
        """Reject invalid measurements and readbacks while preserving cleanup outcomes."""
        tmp_path = Path(self.enterContext(TemporaryDirectory()))
        report, closed = run_comparison(tmp_path, fault)
        self.assertTrue(not report["complete"] and "lowest_rms" not in report)
        self.assertEqual(closed, ["low", "high"])
        self.assertTrue(all(not trial["passed"] and trial["error"] for trial in report["trials"]))
        self.assertTrue(all(trial["cleanup_completed"] == (fault != "cleanup") for trial in report["trials"]))

    test_invalid_trial_cannot_win_initialization = partialmethod(_check_invalid_trial_cannot_win, "initialization")
    test_invalid_trial_cannot_win_bound = partialmethod(_check_invalid_trial_cannot_win, "bound")
    test_invalid_trial_cannot_win_nonfinite = partialmethod(_check_invalid_trial_cannot_win, "nonfinite")
    test_invalid_trial_cannot_win_readback = partialmethod(_check_invalid_trial_cannot_win, "readback")
    test_invalid_trial_cannot_win_cleanup = partialmethod(_check_invalid_trial_cannot_win, "cleanup")

    def test_initial_state_mismatch_is_not_comparable(self) -> None:
        """A successful run from a different initial state cannot win a comparison."""
        tmp_path = Path(self.enterContext(TemporaryDirectory()))

        @contextmanager
        def factory(candidate: GainCandidate) -> Iterator[Trial]:
            """Supply different initial positions to the second candidate.

            Args:
                candidate: Requested parameters.

            Yields:
                Fixture with deliberately different initial state.
            """
            trial = Trial(candidate)
            if candidate.name == "high":
                trial.initial_positions = (0.01,)
            yield trial

        report = compare_gains(
            [GainCandidate("low", {"damping": 1}), GainCandidate("high", {"damping": 2})],
            factory,
            tmp_path,
            steps=1,
            timestep=0.1,
            max_displacement=0.3,
        )
        self.assertTrue(report["trials"][0]["passed"])
        self.assertFalse(report["trials"][1]["passed"])
        self.assertFalse(report["complete"])

    def test_summary_exposes_measured_evidence_and_failures(self) -> None:
        """Keep terminal evidence consistent with saved metrics for successful and failed trials."""
        tmp_path = Path(self.enterContext(TemporaryDirectory()))
        from isaacsim.robot_motion.controllers.tuning import format_gain_report

        report, _ = run_comparison(tmp_path)
        lines = [json.loads(line) for line in format_gain_report(report).splitlines()]
        self.assertTrue(lines[0]["complete"] and lines[0]["max_displacement"] == 0.3)
        self.assertEqual(lines[0]["persistence"], "runtime_only_not_tested")
        self.assertEqual(lines[1]["metrics"]["slider"]["sample_count"], 3)
        self.assertEqual(lines[1]["initial_parameters"], lines[1]["final_parameters"])
        self.assertEqual(lines[1]["position_units"], ["m"])
        self.assertTrue(lines[1]["cleanup_completed"])
        failed, _ = run_comparison(tmp_path, "readback")
        lines = [json.loads(line) for line in format_gain_report(failed).splitlines()]
        self.assertFalse(lines[0]["complete"])
        self.assertTrue(lines[1]["error"] and not lines[1]["passed"])
        self.assertTrue(all("lowest_rms" not in line for line in lines))

    def _check_target_trajectories_must_match(self, different_targets: bool, target_kind: str) -> None:
        """Compare time-varying targets and reject a later candidate's easier trajectory."""
        tmp_path = Path(self.enterContext(TemporaryDirectory()))
        closed = []

        class MovingTrial(Trial):
            def step(self) -> JointSample:
                sample = super().step()
                target = self.count * 0.15
                if different_targets and self.candidate.name == "high" and self.count == 2:
                    target = sample.positions[0] if target_kind == "position" else sample.velocities[0]
                return JointSample(sample.time, sample.positions, sample.velocities, [target])

        @contextmanager
        def factory(candidate: GainCandidate) -> Iterator[Trial]:
            try:
                yield MovingTrial(candidate)
            finally:
                closed.append(candidate.name)

        report = compare_gains(
            [GainCandidate("low", {"damping": 1}), GainCandidate("high", {"damping": 2})],
            factory,
            tmp_path,
            steps=3,
            timestep=0.1,
            max_displacement=0.3,
            target_kind=target_kind,
        )
        self.assertEqual(closed, ["low", "high"])
        self.assertTrue(all(trial["cleanup_completed"] for trial in report["trials"]))
        self.assertIs(report["complete"], not different_targets)
        self.assertIs("lowest_rms" in report, not different_targets)
        self.assertEqual(json.loads((tmp_path / "metrics.json").read_text()), report)
        if different_targets:
            self.assertTrue(report["trials"][0]["passed"])
            self.assertIn("identical target trajectories", report["trials"][1]["error"])
            with (tmp_path / "samples.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 5)

    test_target_trajectories_must_match_false_position = partialmethod(
        _check_target_trajectories_must_match, False, "position"
    )
    test_target_trajectories_must_match_false_velocity = partialmethod(
        _check_target_trajectories_must_match, False, "velocity"
    )
    test_target_trajectories_must_match_true_position = partialmethod(
        _check_target_trajectories_must_match, True, "position"
    )
    test_target_trajectories_must_match_true_velocity = partialmethod(
        _check_target_trajectories_must_match, True, "velocity"
    )

    def _check_interruption_saves_partial_report_and_propagates(self, phase: str) -> None:
        """Persist interruption evidence without starting another candidate or suppressing Ctrl-C."""
        tmp_path = Path(self.enterContext(TemporaryDirectory()))
        started = []
        closed = []

        class InterruptedTrial(Trial):
            def step(self) -> JointSample:
                if phase == "step" and self.count == 1:
                    raise KeyboardInterrupt
                return super().step()

        @contextmanager
        def factory(candidate: GainCandidate) -> Iterator[Trial]:
            started.append(candidate.name)
            if phase == "setup":
                raise KeyboardInterrupt
            try:
                yield InterruptedTrial(candidate)
            finally:
                if phase == "cleanup":
                    raise KeyboardInterrupt
                closed.append(candidate.name)

        with self.assertRaises(KeyboardInterrupt):
            compare_gains(
                [
                    GainCandidate("first", {"damping": 1.0}),
                    GainCandidate("second", {"damping": 2.0}),
                ],
                factory,
                tmp_path,
                steps=3,
                timestep=0.1,
                max_displacement=100,
            )
        report = json.loads((tmp_path / "metrics.json").read_text())
        self.assertEqual(started, ["first"])
        self.assertTrue(not report["complete"] and "lowest_rms" not in report)
        record = report["trials"][0]
        self.assertIn("KeyboardInterrupt", record["error"])
        self.assertFalse(record["passed"])
        self.assertEqual(record["cleanup_completed"], phase == "step")
        self.assertEqual(closed, ["first"] if phase == "step" else [])
        with (tmp_path / "samples.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), {"setup": 0, "step": 1, "cleanup": 3}[phase])
        if rows:
            self.assertEqual(record["metrics"]["slider"]["sample_count"], len(rows))

    test_interruption_saves_partial_report_and_propagates_setup = partialmethod(
        _check_interruption_saves_partial_report_and_propagates, "setup"
    )
    test_interruption_saves_partial_report_and_propagates_step = partialmethod(
        _check_interruption_saves_partial_report_and_propagates, "step"
    )
    test_interruption_saves_partial_report_and_propagates_cleanup = partialmethod(
        _check_interruption_saves_partial_report_and_propagates, "cleanup"
    )
