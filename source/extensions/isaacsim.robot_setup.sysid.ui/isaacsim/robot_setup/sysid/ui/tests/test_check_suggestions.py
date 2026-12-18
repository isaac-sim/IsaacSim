# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for the actionable suggestions extracted from a Check report."""

from types import SimpleNamespace

import omni.kit.test
from isaacsim.robot_setup.sysid.calibration.telemetry_quality import COMMAND_LAG_WARN_SAMPLES
from isaacsim.robot_setup.sysid.ui.check_suggestions import (
    SUGGESTION_KIND_COMMAND_ALIGNMENT,
    SUGGESTION_KIND_FEEDFORWARD,
    extract_check_suggestions,
)


def _report(*, feedforward: dict | None = None, command_lag: dict | None = None) -> SimpleNamespace:
    return SimpleNamespace(
        presolve={"feedforward": feedforward} if feedforward is not None else None,
        telemetry_quality={"command_lag": command_lag} if command_lag is not None else {},
    )


class CheckSuggestionTests(omni.kit.test.AsyncTestCase):
    async def test_clean_report_has_no_suggestions(self) -> None:
        self.assertEqual(extract_check_suggestions(_report()), [])
        matching = _report(feedforward={"recommended": "gravity", "configured": "gravity"})
        self.assertEqual(extract_check_suggestions(matching), [])

    async def test_feedforward_mismatch_recommends_the_better_mode(self) -> None:
        report = _report(
            feedforward={"recommended": "gravity", "configured": "none", "residual_rms": {"none": 2.0, "gravity": 0.1}}
        )
        (suggestion,) = extract_check_suggestions(report)
        self.assertEqual(suggestion.kind, SUGGESTION_KIND_FEEDFORWARD)
        self.assertEqual(suggestion.value, "gravity")
        self.assertIn("none 2 / gravity 0.1", suggestion.detail)

    async def test_command_lag_suggests_a_correction_only_above_the_warning_threshold(self) -> None:
        lag = {
            "suggested_command_alignment_seconds": 0.02,
            "common_mode_lag_samples": COMMAND_LAG_WARN_SAMPLES + 1.0,
            "common_mode_lag_seconds": 0.02,
        }
        (suggestion,) = extract_check_suggestions(_report(command_lag=lag))
        self.assertEqual(suggestion.kind, SUGGESTION_KIND_COMMAND_ALIGNMENT)
        self.assertEqual(suggestion.value, 0.02)

        lag["common_mode_lag_samples"] = COMMAND_LAG_WARN_SAMPLES
        self.assertEqual(extract_check_suggestions(_report(command_lag=lag)), [])
