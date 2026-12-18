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

"""Validation statuses, report publication, the validation phase boundary, and profile checks."""

from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import omni.kit.test
from isaacsim.benchmark.services import benchmark_profiles
from isaacsim.benchmark.services import validation_report as validation
from isaacsim.benchmark.services.base_benchmark import BaseIsaacBenchmark


class _Benchmark:
    """Stands in for a benchmark in its measured phase, recording what validation stores."""

    def __init__(self) -> None:
        self.benchmark_name = "benchmark_camera"
        self.loading_audit = {"audit_id": "a1", "physics_at_completion": {"physics_steps": 22}}
        self.stored: list[tuple[str, str, object]] = []
        self.calls: list[str] = []

    def begin_validation(self) -> None:
        self.calls.append("begin_validation")

    def store_custom_measurement(self, phase: str, measurement: object) -> None:
        self.stored.append((phase, measurement.name, measurement.value))

    def stop(self) -> None:
        self.calls.append("stop")


class TestStatuses(omni.kit.test.AsyncTestCase):
    """Canonical runs need a matching reference; custom configurations are not referenced and do not fail."""

    def test_statuses(self) -> None:
        passed, failed, incomplete = ({"status": status} for status in (1, 0, -1))
        matched, mismatched, unreferenced = ({"status": status} for status in (1, 0, -1))
        keys = (
            "validation_execution_status",
            "reference_status",
            "correctness_status",
            "performance_valid",
            "canonical_configuration",
        )
        cases = (
            (([passed], matched, True), (1, 1, 1, 1, 1)),
            (([passed], mismatched, True), (1, 0, 0, 0, 1)),
            (([passed], unreferenced, False), (1, -1, -1, 1, 0)),
            (([passed, failed], matched, True), (0, 1, 0, 0, 1)),
            (([passed, incomplete], unreferenced, False), (0, -1, -1, 0, 0)),
            (([], matched, True), (0, 1, -1, 0, 1)),
        )
        for arguments, expected in cases:
            with self.subTest(arguments=arguments):
                statuses = validation.compute_statuses(*arguments)
                self.assertEqual(tuple(statuses[key] for key in keys), expected)

    def test_canonical_variants(self) -> None:
        variants = {
            "rotary": "--num-frames 10 --lidar-type Rotary",
            "solid_state": "--num-frames 10 --lidar-type Solid_State",
        }
        runner = [
            "--portable-root",
            "portable_root",
            "--reset-user",
            "--/app/x=1",
            "--no-window",
            "--backend-type",
            "JSON",
        ]
        match = validation.match_variant
        self.assertEqual(match(["--num-frames", "10", "--lidar-type", "Rotary", *runner], variants), "rotary")
        self.assertEqual(match(["--lidar-type", "Solid_State", "--num-frames", "10"], variants), "solid_state")
        self.assertIsNone(match(["--num-frames", "10"], variants))
        self.assertIsNone(match(["--num-frames", "10", "--lidar-type", "Rotary", "--num-gpus", "1"], variants))
        self.assertIsNone(match([], {}))
        self.assertEqual(validation.parse_arguments(["--a=1", "--b", "x", "y"]), {"--a": ("1",), "--b": ("x", "y")})

    def test_reference_root_is_found_next_to_the_script(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            benchmarks = Path(folder) / "benchmarks"
            (benchmarks / "workflows").mkdir(parents=True)
            self.assertIsNone(validation.find_reference_root(benchmarks / "benchmark_camera.py"))
            (benchmarks / validation.REFERENCE_DIRECTORY).mkdir()
            root = (benchmarks / validation.REFERENCE_DIRECTORY).resolve()
            self.assertEqual(validation.find_reference_root(benchmarks / "benchmark_camera.py"), root)
            self.assertEqual(validation.find_reference_root(benchmarks / "workflows" / "benchmark_workflow.py"), root)

    def test_gpu_inventory(self) -> None:
        gpus = validation.read_gpu_inventory("0, NVIDIA A40, 595.58.03, 8.6\n1, NVIDIA L40S, 595.58.03, 8.9\nbad\n")
        self.assertEqual([(gpu["index"], gpu["architecture"]) for gpu in gpus], [(0, "Ampere"), (1, "Ada")])


class TestReport(omni.kit.test.AsyncTestCase):
    """Reports keep arrays as artifacts, publish only statuses as KPIs, and survive bad metrics."""

    async def test_unselected_reference_fails_with_its_reason(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            report = validation.ValidationReport(
                "benchmark_camera",
                {"num_frames": 10},
                Path(folder),
                reference_root=Path(folder),
                variant="default",
                reference_error="Reference not selected: render sharing undetermined (no masks)",
            )
            report.check("render_sharing_determined", False, "no masks")
            result = report.finalize()
            self.assertEqual(result["metrics"]["reference_status"], 0)
            self.assertEqual(result["metrics"]["validation_execution_status"], 0)
            self.assertIn("render sharing undetermined", result["details"]["reference"]["reason"])
            self.assertNotIn("No reference", result["details"]["reference"]["reason"])

    async def test_publish_writes_report_and_status_kpis(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            report = validation.ValidationReport("benchmark_x", {"num_frames": 10}, Path(folder))
            report.check("robot_count", True)
            report.save_array("robot_0_position_m", np.zeros(3))
            report.metrics.update(count=np.int64(3), ratio=float("nan"), vector=[1, 2])
            benchmark = _Benchmark()
            result = report.publish(benchmark, "validation_1_robots")
            self.assertEqual({name for _, name, _ in benchmark.stored}, set(validation.STATUS_METRICS))
            self.assertEqual({phase for phase, _, _ in benchmark.stored}, {"validation_1_robots"})
            written = json.loads((report.directory / "validation.json").read_text())
            self.assertEqual(written["metrics"]["count"], 3)
            self.assertNotIn("ratio", written["metrics"])
            self.assertEqual([artifact["path"] for artifact in written["artifacts"]], ["robot_0_position_m.npy"])
            self.assertEqual(
                [(check["name"], check["status"]) for check in result["checks"]],
                [("robot_count", 1), ("finite_metrics", 0)],
            )
            self.assertEqual(written["metrics"]["performance_valid"], 0)
            with self.assertRaises(RuntimeError):
                validation.require_validation_execution(result)

    async def test_run_and_finish_validation(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            environment = {validation.OUTPUT_ENV: folder}
            with patch.dict(os.environ, environment):
                benchmark = _Benchmark()
                result = validation.finish_validation(
                    benchmark, {"num_frames": 1}, lambda report: report.check("ok", True)
                )
                self.assertEqual(benchmark.calls, ["begin_validation", "stop"])
                metrics = result["metrics"]
                # The Kit test process does not run with the camera benchmark's canonical arguments.
                self.assertEqual(
                    (
                        metrics["validation_execution_status"],
                        metrics["reference_status"],
                        metrics["canonical_configuration"],
                    ),
                    (1, -1, 0),
                )
                self.assertEqual(
                    result["details"]["profile_policy"]["validation_checks"], ["rgb_golden", "segmentation"]
                )
                self.assertEqual(result["details"]["profile_policy"]["start_contract"], "fixed_step_start_v1")
                self.assertIn("cpu_model", result["details"]["provenance"])
                self.assertTrue((Path(folder) / "benchmark_camera" / result["run_id"] / "loading.json").is_file())

                def broken(report: validation.ValidationReport) -> None:
                    raise ValueError("capture failed")

                benchmark = _Benchmark()
                with self.assertRaises(RuntimeError):
                    validation.finish_validation(benchmark, {}, broken)
                # Benchmark metrics are written even when validation fails.
                self.assertEqual(benchmark.calls, ["begin_validation", "stop"])

    def test_begin_validation_stops_measurement_only(self) -> None:
        benchmark = BaseIsaacBenchmark.__new__(BaseIsaacBenchmark)
        benchmark._loading_failed = False
        benchmark._active_recorders = set()
        for phase in ("loading", "validation"):
            benchmark.context = SimpleNamespace(phase=phase)
            with self.subTest(phase=phase), self.assertRaises(RuntimeError):
                benchmark.begin_validation()
        benchmark.context = SimpleNamespace(phase="benchmark_10_robots")
        with patch.object(BaseIsaacBenchmark, "_store_measurements_impl") as store:
            benchmark.begin_validation()
            store.assert_not_called()
            self.assertEqual(benchmark.context.phase, "validation")
            benchmark.context.phase = "benchmark"
            benchmark._active_recorders = {object()}
            benchmark.begin_validation()
            store.assert_called_once()
        benchmark._loading_failed = True
        benchmark.context.phase = "benchmark"
        with self.assertRaises(RuntimeError):
            benchmark.begin_validation()

    def test_profiles_require_known_validation_checks(self) -> None:
        valid = {"validation_checks": ["depth"], "variants": {"default": "--num-frames 10"}}
        cases = (
            {},
            {"validation_checks": []},
            {"validation_checks": ["golden"]},
            {"validation_checks": ["depth", "depth"]},
            {**valid, "variants": ["--num-frames 10"]},
            {**valid, "variants": {"default": ""}},
            {**valid, "variants": {"Rotary Lidar": "--num-frames 10"}},
            {**valid, "reference_parts": {"other": ["population_0"]}},
            {**valid, "reference_parts": {"default": []}},
            {**valid, "render_sharing_split": {"other": "reason"}},
            {**valid, "render_sharing_split": {"default": ""}},
            {**valid, "variants": {"alone": "--num-frames 10"}},
            {**valid, "variants": {"rgb_shared": "--num-frames 10"}},
        )
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "profiles.json"
            for profile in cases:
                manifest = {
                    "schema_version": 3,
                    "defaults": {
                        "start_mode": "timeline_playback",
                        "warmup_updates": 20,
                        "variants": {},
                    },
                    "profiles": {"benchmark_x": profile},
                }
                path.write_text(json.dumps(manifest))
                with self.subTest(profile=profile), self.assertRaises(ValueError):
                    benchmark_profiles.read_profiles(path)
