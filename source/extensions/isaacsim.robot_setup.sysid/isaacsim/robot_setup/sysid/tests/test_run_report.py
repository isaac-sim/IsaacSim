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

# ruff: noqa: ANN001, D101, D102

"""Tests for report artifacts and parameter summaries."""

from __future__ import annotations

import tempfile
from pathlib import Path
from types import SimpleNamespace

import omni.kit.test
import torch
from isaacsim.robot_setup.sysid.schema_validation import _RUN_REPORT_V4_ADDED_KEYS, validate_sysid_run_report_payload

from ..contracts.parameter_types import SysIdParameterEntry, SysIdParameterType
from ..contracts.rollout_result import SysIdRolloutPlotData
from ..host.run_report import (
    SYSID_RUN_REPORT_SCHEMA_VERSION,
    SysIdRunReport,
    _parameter_rows,
    write_validation_artifacts,
)
from ..ingest.trajectory_segments import ChunkValidationMetric


def _empty_report() -> SysIdRunReport:
    return SysIdRunReport(
        report_schema_version=SYSID_RUN_REPORT_SCHEMA_VERSION,
        run_spec={},
        schema_issues=[],
        telemetry_quality={},
        backend="lm",
        simulation_engine="isaac_sim",
        newton_config=None,
        robot_prim_path="/World/Robot",
        train_chunks=[],
        untuned_validation_metrics=[],
        tuned_validation_metrics=[],
        untuned_validation_summary={},
        tuned_validation_summary={},
        validation_comparison={},
        validation_artifacts={},
        resampling_diagnostics=[],
        tuning_assessment={},
        parameters=[],
        command_alignment_seconds=0.0,
        actuator_command_delay_seconds={},
        parameters_written=False,
        provenance_path="",
        final_status=None,
        last_accepted_status=None,
        selected_status=None,
    )


class RunReportTests(omni.kit.test.AsyncTestCase):

    async def test_report_schema_reads_legacy_versions_and_requires_their_fields(self) -> None:
        for version in (3, 4, 5, SYSID_RUN_REPORT_SCHEMA_VERSION):
            payload = _empty_report().to_dict()
            payload["report_schema_version"] = version
            if version != SYSID_RUN_REPORT_SCHEMA_VERSION:
                # Version 6 added this field, and version 5 still carried the tuned aliases.
                payload.pop("cancelled")
            if version == 5:
                payload["validation_metrics"] = []
                payload["validation_summary"] = {}
            if version == 3:
                for key in _RUN_REPORT_V4_ADDED_KEYS:
                    payload.pop(key)
            issues = validate_sysid_run_report_payload(payload)
            self.assertEqual(
                [issue.severity for issue in issues], [] if version == SYSID_RUN_REPORT_SCHEMA_VERSION else ["warning"]
            )
            payload.pop("parameters")
            self.assertEqual(
                [issue.path for issue in validate_sysid_run_report_payload(payload) if issue.severity == "error"],
                ["$.parameters"],
            )
        payload = _empty_report().to_dict()
        payload["report_schema_version"] = 99
        self.assertEqual(
            [issue.path for issue in validate_sysid_run_report_payload(payload) if issue.severity == "error"],
            ["$.report_schema_version"],
        )

    async def test_validation_artifacts_include_all_channels(self) -> None:
        rollout = SysIdRolloutPlotData(
            times=[0.0, 0.1, 0.2],
            measured_positions=[[0.0, 0.1, 0.2]],
            simulated_positions=[[0.0, 0.11, 0.19]],
            measured_velocities=[[1.0, 1.0, 1.0]],
            simulated_velocities=[[0.9, 0.9, 0.9]],
            measured_efforts=[[2.0, 2.0, 2.0]],
            simulated_efforts=[[1.5, 1.5, 1.5]],
        )
        metric = ChunkValidationMetric(
            name="holdout",
            role="validation",
            excitation="sine",
            start=0.0,
            end=0.2,
            sample_count=3,
            cost=0.1,
            normalized_cost=0.1,
            position_rmse=0.01,
            velocity_rmse=0.1,
            torque_rmse=0.5,
        )
        result = SimpleNamespace(
            tuned_validation_rollouts=[rollout],
            untuned_validation_rollouts=[rollout],
            tuned_validation_metrics=[metric],
            untuned_validation_metrics=[metric],
        )
        with tempfile.TemporaryDirectory() as directory:
            artifacts = write_validation_artifacts(result, directory)
            for key in (
                "joint_position_overlay_png",
                "joint_velocity_overlay_png",
                "joint_angle_delta_png",
                "joint_effort_overlay_png",
                "rmse_bar_png",
            ):
                with self.subTest(artifact=key):
                    path = Path(artifacts[key])
                    # The writer resolves the folder, which expands a Windows short name.
                    self.assertEqual(path.parent, Path(directory).resolve())
                    self.assertEqual(path.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
            self.assertFalse(any(value for key, value in artifacts.items() if key.endswith("skipped_reason")))

            empty = write_validation_artifacts(SimpleNamespace(), directory)
            self.assertFalse(any(value for key, value in empty.items() if key.endswith("_png")))
            self.assertIn("no validation", empty["rmse_bar_skipped_reason"])

    async def test_parameter_rows_merge_confidence_by_index(self) -> None:
        entry = SysIdParameterEntry(SysIdParameterType.JOINT_FRICTION, dof_index=0)
        prepared = SimpleNamespace(
            config=SimpleNamespace(
                theta_initial=torch.tensor([1.0]),
                theta_authored_initial=torch.tensor([0.8]),
                param_entries=[entry],
                trajectory=SimpleNamespace(num_joints=1),
            )
        )
        result = SimpleNamespace(
            selected_status=SimpleNamespace(theta=[1.2]),
            parameter_confidence={
                "entries": [
                    {
                        "index": 0,
                        "verdict": "well_constrained",
                        "ten_percent_range": 0.05,
                        "step": 0.01,
                        "at_noise_floor": False,
                    }
                ]
            },
        )

        rows = _parameter_rows(prepared, result)

        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(rows[0]["initial"], 0.8)
        self.assertAlmostEqual(rows[0]["delta"], 0.4)
        self.assertEqual(rows[0]["confidence"]["verdict"], "well_constrained")
        self.assertAlmostEqual(rows[0]["confidence"]["ten_percent_range"], 0.05)
