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

"""Reference expectations, the hardware-agnostic key, calibration with floors, and reference lookup."""

from __future__ import annotations

import copy
import json
import tempfile
from pathlib import Path

import numpy as np
import omni.kit.test
from isaacsim.benchmark.services import benchmark_profiles
from isaacsim.benchmark.services import validation_references as references
from PIL import Image


def make_report(
    directory: Path,
    *,
    run_id: str,
    cpu: str = "Xeon",
    compute_cap: str = "8.6",
    gpus: int = 1,
    offset: float = 0.0,
    brightness: int = 200,
    variant: str | None = "default",
) -> tuple[dict, Path]:
    """Write a minimal executed report with endpoint, statistic, coverage, and golden-image artifacts."""
    directory.mkdir(parents=True)
    artifacts = []

    def add(path: Path) -> None:
        artifacts.append(references.describe_file(path, directory))

    for name, values in (
        ("robot_0_position_m", np.array([1.0 + offset, 2.0, 0.0])),
        ("robot_0_orientation_wxyz", np.array([1.0, 0.0, 0.0, 0.0])),
    ):
        np.save(directory / f"{name}.npy", values, allow_pickle=False)
        add(directory / f"{name}.npy")
    image = np.zeros((16, 16, 4), dtype=np.uint8)
    image[..., 3] = 255
    image[:8, :, 0] = brightness
    Image.fromarray(image).save(directory / "product_0_rgba.png")
    add(directory / "product_0_rgba.png")
    coverage = {
        "scope": references.COVERAGE_SCOPE,
        "resolution": [16, 16],
        "classes": {"/World/A": 0.6, "UNMAPPED": 0.4},
    }
    (directory / "product_0_class_coverage.json").write_text(json.dumps(coverage))
    add(directory / "product_0_class_coverage.json")
    report = {
        "schema_version": 1,
        "contract_id": references.CONTRACT_ID,
        "benchmark_id": "benchmark_example",
        "run_id": run_id,
        "configuration": {
            "num_frames": 10,
            "products": [{"path": f"/Render/RenderProduct_{run_id}", "transform": [1.0]}],
        },
        "details": {
            "isaac_sim_version": "6.3",
            "profile_policy": {
                "start_contract": "fixed_step_start_v1",
                "start_mode": "timeline_playback",
                "warmup_updates": 20,
                "validation_checks": ["robot_endpoints", "pointcloud", "rgb_golden", "segmentation"],
            },
            "execution_mode": {"/app/asyncRendering": False, "/renderer/multiGpu/currentGpuCount": gpus},
            "reference": {"variant": variant},
            "provenance": {
                "cpu_model": cpu,
                "gpus": [{"name": "GPU", "architecture": references.gpu_architecture(compute_cap)}] * gpus,
                "ci": {"CI_PIPELINE_ID": "1", "CI_JOB_ID": run_id},
            },
        },
        "artifacts": artifacts,
        "metrics": {
            "validation_execution_status": 1,
            "product_1_valid_return_count": 1000 + 10 * offset,
            "product_1_range_q95_m": 9.0,
            "product_1_range_q50_m": 5.0 + offset,
            "unrelated_metric": 3.0,
        },
        "checks": [],
    }
    (directory / "validation.json").write_text(json.dumps(report))
    return report, directory


def calibrated(root: Path, **overrides: object) -> tuple[dict, list]:
    runs = [make_report(root / name, run_id=name, **overrides) for name in ("a", "b", "c")]
    return references.calibrate(runs), runs


def write(root: Path, result: dict) -> Path:
    reference = result["reference"]
    directory = root / reference["benchmark_id"] / reference["variant"]
    directory.mkdir(parents=True)
    for name, image in result["images"].items():
        (directory / f"{name}.png").write_bytes(Path(image).read_bytes())
    path = directory / references.REFERENCE_FILE
    path.write_text(json.dumps(reference, indent=2, sort_keys=True))
    return path


class TestExpectations(omni.kit.test.AsyncTestCase):
    """Features come from known artifacts and metrics; residuals are kind-specific."""

    async def test_features_and_residuals(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            report, directory = make_report(Path(folder) / "run", run_id="r")
            features = references.extract_features(report, directory)
            self.assertEqual(
                {name: kind for name, (kind, _) in features.items()},
                {
                    "robot_0_position_m": "position",
                    "robot_0_orientation_wxyz": "quaternion",
                    "product_0_rgba": "rgb",
                    "product_0_class_coverage": "coverage",
                    "product_1_valid_return_count": "count",
                    "product_1_range_q50_m": "scalar",
                },
            )
        self.assertEqual(
            references.compute_residuals("quaternion", [1.0, 0, 0, 0], [-1.0, 0, 0, 0]), {"angle_rad": 0.0}
        )
        self.assertEqual(references.compute_residuals("count", 1001.0, 1000.0), {"relative_error": 0.001})
        self.assertEqual(references.compute_residuals("count", 1.0, 0.0), {"relative_error": 1.0})
        self.assertAlmostEqual(references.compute_residuals("position", [[0, 0, 0]], [[3, 4, 0]])["distance_m"], 5.0)
        with self.assertRaises(ValueError):
            references.compute_residuals("vector", [1.0, 2.0], [1.0])
        coverage = {"resolution": [2, 2], "classes": {"/World/A": 0.5, "UNMAPPED": 0.5}}
        moved = {"resolution": [2, 2], "classes": {"/World/B": 0.5, "UNMAPPED": 0.5}}
        self.assertEqual(references.compute_residuals("coverage", moved, coverage)["class_set_mismatch"], 2)

    async def test_artifact_paths_stay_inside_the_run(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            report, directory = make_report(root / "run", run_id="r")
            image = (directory / "product_0_rgba.png").read_bytes()
            outside = root / "outside"
            outside.mkdir()
            (outside / "product_0_rgba.png").write_bytes(image)
            # A relative path, including one through a subdirectory, still resolves inside the run.
            (directory / "nested").mkdir()
            (directory / "nested" / "product_1_rgba.png").write_bytes(image)
            nested = {**report, "artifacts": [*report["artifacts"], {"path": "nested/product_1_rgba.png"}]}
            features = references.extract_features(nested, directory)
            self.assertEqual(features["product_0_rgba"][1], (directory / "product_0_rgba.png").resolve())
            self.assertEqual(features["product_1_rgba"][1], (directory / "nested/product_1_rgba.png").resolve())
            # A run directory reached through a symbolic link is read like the directory itself.
            link = root / "link"
            try:
                link.symlink_to(directory, target_is_directory=True)
            except OSError:  # Windows without the symlink privilege.
                pass
            else:
                self.assertEqual(references.extract_features(report, link).keys(), features.keys() - {"product_1_rgba"})
            for escaping in ("../outside/product_0_rgba.png", str(outside / "product_0_rgba.png")):
                with self.subTest(path=escaping):
                    tampered = {**report, "artifacts": [{"path": escaping}]}
                    with self.assertRaisesRegex(ValueError, "resolves outside"):
                        references.extract_features(tampered, directory)

    def test_floors_and_statistics(self) -> None:
        self.assertEqual(references.floors_for("product_0_range_q50_m", "scalar"), {"abs_error": 0.1})
        self.assertEqual(references.floors_for("product_0_valid_return_count", "count"), {"relative_error": 2e-3})
        self.assertEqual(references.floors_for("robot_0_position_m", "position"), {"distance_m": 1e-4})
        self.assertEqual(references.floors_for("product_0_depth_mean_m", "scalar"), {"abs_error": 0.2})
        tight = {"kind": "position", "limits": {"distance_m": 0.0}}
        self.assertEqual(references.effective_limits("robot_0_position_m", tight), {"distance_m": 1e-4})
        loose = {"kind": "position", "limits": {"distance_m": 0.5}}
        self.assertEqual(references.effective_limits("robot_0_position_m", loose), {"distance_m": 0.5})
        quaternion = np.array([0.70710677, 0.0, 0.0, 0.70710677], dtype=np.float32)
        self.assertAlmostEqual(references.heading_from_quaternion(quaternion), np.pi / 2, places=6)
        coverage = references.instance_coverage(np.array([[1, 1], [2, 3]], dtype=np.uint32), {"1": "/World/a"})
        self.assertEqual(coverage["classes"], {"/World/a": 0.5, "UNMAPPED": 0.5})
        self.assertEqual(references.return_statistics([1.0, 3.0])["range_mean_m"], 2.0)


class TestVariants(omni.kit.test.AsyncTestCase):
    """References are named by variant, and calibration groups hardware without keying on it."""

    def test_reference_names(self) -> None:
        self.assertEqual(references.reference_name("rotary"), "rotary")
        self.assertEqual(references.reference_name("default", "population_1"), "population_1")
        self.assertEqual(references.reference_name("carter", "population_1"), "carter_population_1")

    def test_render_sharing(self) -> None:
        def audit(*masks: object) -> dict:
            paths = [f"/rp_{index}" for index in range(len(masks))]
            return {
                "expected_render_products": paths,
                "products": {path: {"device_mask": mask} for path, mask in zip(paths, masks)},
            }

        # CI: one GPU puts both cameras on device 1; two GPUs put camera 1 on device 2.
        self.assertEqual(references.render_sharing_part(audit(1, 1))[0], "shared")
        part, evidence = references.render_sharing_part(audit(1, 2))
        self.assertEqual((part, evidence["decision"]), ("alone", "alone"))
        self.assertEqual(evidence["device_masks"], {"/rp_0": 1, "/rp_1": 2})
        self.assertEqual(references.render_sharing_part(audit(1, 2, 3))[0], "shared")
        self.assertEqual(references.render_sharing_part(audit(1))[0], "alone")
        malformed = (
            {"expected_render_products": ["/rp_0"], "products": None},
            {"expected_render_products": ["/rp_0"], "products": {"/rp_0": None}},
            {"expected_render_products": None},
        )
        for broken in (
            audit(1, None),
            audit(0, 2),
            {},
            {"expected_render_products": ["/rp_0"], "products": {}},
            *malformed,
        ):
            part, evidence = references.render_sharing_part(broken)
            self.assertIsNone(part)
            self.assertIn("error", evidence)

    async def test_hardware_does_not_split_variants(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            runs = [
                make_report(root / "a", run_id="a"),
                make_report(root / "b", run_id="b", cpu="EPYC", compute_cap="8.9", gpus=2),
                make_report(root / "c", run_id="c", cpu="EPYC", compute_cap="8.9"),
            ]
            self.assertEqual(references.hardware_group(runs[1][0]), "EPYC | Ada")
            result = references.calibrate(runs)
            self.assertEqual(result["reference"]["variant"], "default")
            self.assertEqual([run["job"] for run in result["runs"]], ["a", "b", "c"])
            mixed = runs[:2] + [make_report(root / "d", run_id="d", variant="other")]
            with self.assertRaises(ValueError):
                references.calibrate(mixed)
            custom = runs[:2] + [make_report(root / "e", run_id="e", variant=None)]
            with self.assertRaises(ValueError):
                references.calibrate(custom)

    def test_profile_checks_match(self) -> None:
        self.assertEqual(set(benchmark_profiles.VALIDATION_CHECKS), set(references.VALIDATION_CHECKS))


class TestCalibration(omni.kit.test.AsyncTestCase):
    """Calibration takes medians, applies floors and margins, and reports GPU-count dependence."""

    async def test_identical_runs_get_floor_limits(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            result, _ = calibrated(Path(folder))
            expectations = result["reference"]["expectations"]
            self.assertNotIn("unrelated_metric", expectations)
            self.assertEqual(expectations["robot_0_position_m"]["limits"], {"distance_m": 1e-4})
            self.assertEqual(expectations["product_1_range_q50_m"]["limits"], {"abs_error": 0.1})
            self.assertEqual(expectations["product_0_rgba"]["expected"], "product_0_rgba.png")
            self.assertEqual(result["gpu_count_discrepancies"], [])
            self.assertEqual(set(result["reference"]), {"schema_version", "benchmark_id", "variant", "expectations"})
            references.validate_reference(result["reference"])

    async def test_margin_and_gpu_count_discrepancy(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            runs = [
                make_report(root / "a", run_id="a", offset=0.0),
                make_report(root / "b", run_id="b", offset=0.001),
                make_report(root / "c", run_id="c", gpus=2, offset=0.0, brightness=120),
                make_report(root / "d", run_id="d", gpus=2, offset=0.001, brightness=120),
            ]
            result = references.calibrate(runs)
            reference = result["reference"]
            self.assertAlmostEqual(reference["expectations"]["robot_0_position_m"]["limits"]["distance_m"], 0.0015)
            self.assertEqual([item["expectation"] for item in result["gpu_count_discrepancies"]], ["product_0_rgba"])
            with self.assertRaises(ValueError):
                references.calibrate(runs[:2])


class TestComparison(omni.kit.test.AsyncTestCase):
    """A canonical variant must match its shipped reference; custom configurations are not referenced."""

    async def test_reference_outcomes(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            result, runs = calibrated(root / "runs")
            report, directory = runs[0]

            def compare(reference_root: Path | None, name: str | None = "default") -> dict:
                return references.compare_reference(report, directory, reference_root, name=name)

            missing = compare(root / "refs")
            self.assertEqual(missing["status"], 0)
            self.assertIn("No reference for benchmark_example/default", missing["reason"])
            self.assertIn("update_benchmark_references.py", missing["reason"])
            custom = compare(root / "refs", name=None)
            self.assertEqual(custom["status"], -1)
            self.assertIn("not referenced", custom["reason"])
            write(root / "refs", result)
            passed = compare(root / "refs")
            self.assertEqual(passed["status"], 1, passed)
            self.assertTrue(all(item["status"] == 1 for item in passed["comparisons"]))
            self.assertEqual(compare(root / "refs", name=None)["status"], -1)
            moved, moved_directory = make_report(root / "moved", run_id="moved", offset=0.5)
            failed = references.compare_reference(moved, moved_directory, root / "refs", name="default")
            self.assertEqual(failed["status"], 0)
            self.assertIn("Results differ from the shipped reference", failed["reason"])
            self.assertIn("regenerate references with tools/isaac/update_benchmark_references.py", failed["reason"])
            names = {item["name"] for item in failed["comparisons"] if item["status"] == 0}
            self.assertEqual(
                names,
                {
                    "reference_robot_0_position_m",
                    "reference_product_1_range_q50_m",
                    "reference_product_1_valid_return_count",
                },
            )

    async def test_paths_outside_their_directory_fail(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            result, runs = calibrated(root / "runs")
            report, directory = runs[0]
            path = write(root / "refs", result)
            tampered = {**report, "artifacts": [{"path": "../b/product_0_rgba.png"}]}
            outcome = references.compare_reference(tampered, directory, root / "refs", name="default")
            self.assertEqual(outcome["status"], 0)
            self.assertIn("resolves outside", outcome["reason"])
            escaped = references.compare_reference(
                {**report, "benchmark_id": "../runs"}, directory, root / "refs", name="a"
            )
            self.assertEqual(escaped["status"], 0)
            self.assertIn("Invalid reference name", escaped["reason"])
            escaping = copy.deepcopy(result["reference"])
            escaping["expectations"]["product_0_rgba"]["expected"] = "../../../runs/b/product_0_rgba.png"
            path.write_text(json.dumps(escaping))
            golden = references.compare_reference(report, directory, root / "refs", name="default")
            failed = {item["name"]: item["reason"] for item in golden["comparisons"] if item["status"] == 0}
            self.assertEqual(list(failed), ["reference_product_0_rgba"])
            self.assertIn("resolves outside", failed["reference_product_0_rgba"])

    async def test_invalid_references_fail(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            result, runs = calibrated(root / "runs")
            reference = result["reference"]
            reference["expectations"]["robot_0_position_m"]["limits"]["distance_m"] = -1.0
            with self.assertRaises(ValueError):
                references.validate_reference(reference)
            reference["expectations"]["robot_0_position_m"]["limits"]["distance_m"] = 0.0
            references.validate_reference(reference)
            del reference["expectations"]["robot_0_position_m"]["expected"]
            with self.assertRaises(ValueError):
                references.validate_reference(reference)
            report, directory = runs[0]
            path = write(root / "refs", calibrated(root / "again")[0])
            path.write_text(json.dumps({**json.loads(path.read_text()), "variant": "other"}))
            outcome = references.compare_reference(report, directory, root / "refs", name="default")
            self.assertEqual(outcome["status"], 0)
            self.assertIn("Invalid reference", outcome["reason"])
            path.write_text("{not json")
            corrupt = references.compare_reference(report, directory, root / "refs", name="default")
            self.assertEqual(corrupt["status"], 0)
            self.assertIn("Invalid reference", corrupt["reason"])
