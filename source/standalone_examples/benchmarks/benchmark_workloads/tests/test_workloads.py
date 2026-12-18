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

"""Unit tests of the pure workload checks; run with ``python.sh`` (no Kit app is started)."""

from __future__ import annotations

import importlib.util
import json
import re
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from benchmark_workloads import robots, sdg  # noqa: E402


class _Report:
    """Records checks, metrics, and saved arrays like ``ValidationReport``."""

    def __init__(self, directory: Path) -> None:
        self.directory = directory
        self.checks: dict[str, int] = {}
        self.metrics: dict[str, object] = {}
        self.details: dict[str, object] = {}
        self.arrays: dict[str, np.ndarray] = {}

    def check(self, name: str, passed: bool, reason: str = "") -> None:
        self.checks[name] = int(bool(passed))

    def save_array(self, name: str, values: object) -> np.ndarray:
        self.arrays[name] = np.asarray(values)
        return self.arrays[name]


class TestRobots(unittest.TestCase):
    """Robot, controller, and recording checks."""

    def setUp(self) -> None:
        """Create a scratch report directory."""
        self.folder = tempfile.TemporaryDirectory()
        self.root = Path(self.folder.name)
        self.report = _Report(self.root)

    def tearDown(self) -> None:
        """Remove the scratch report directory."""
        self.folder.cleanup()

    def test_joint_limit_excess_is_normalized_by_range(self) -> None:
        """Joint excess is measured beyond each limit, relative to the joint range."""
        robots.record_joint_limits(self.report, [[0.0, 2.2], [0.5, -0.1]], [[0.0, 0.0]] * 2, [[1.0, 2.0]] * 2)
        self.assertEqual(self.report.metrics["joint_limit_violations"], 2)
        self.assertAlmostEqual(self.report.metrics["joint_limit_excess_fraction_max"], 0.1)

    def test_tool_attachment_follows_fixed_joints_only(self) -> None:
        """The tool chain reaches a rigid body through fixed joints and rejects moving joints."""
        urdf = self.root / "robot.urdf"
        urdf.write_text("""<robot name="r">
            <joint name="hand_tcp" type="fixed"><parent link="hand"/><child link="tcp"/><origin xyz="0 0 0.1" rpy="0 0 0"/></joint>
            <joint name="finger" type="prismatic"><parent link="hand"/><child link="finger"/></joint>
            </robot>""")
        attachment = robots.resolve_tool_attachment(urdf, "tcp", {"hand": "/robot/hand"})
        self.assertEqual(attachment["body_path"], "/robot/hand")
        self.assertEqual(attachment["tool_to_body"][3][:3], [0.0, 0.0, 0.1])
        with self.assertRaises(ValueError):
            robots.resolve_tool_attachment(urdf, "finger", {"hand": "/robot/hand"})

    def test_controller_steps_and_recording(self) -> None:
        """Controller work counts and recordings must match the measured steps."""
        robots.check_controller_steps(self.report, 10, 10)
        robots.check_controller_steps(self.report, 9, 10)
        self.assertEqual(self.report.checks["controller_runs_each_physics_step"], 0)
        folder = self.root / "state" / "common"
        folder.mkdir(parents=True)
        for step in range(3):
            np.savez(folder / f"{step:08d}.npz", **{"robot.position": np.array([step, 0.0, 0.0])})
        robots.check_recording(self.report, self.root, 3, {"robot.position": np.array([2.0, 0.0, 0.0])})
        self.assertEqual(
            self.report.checks,
            {"controller_runs_each_physics_step": 0, "recording_frame_inventory": 1, "recording_matches_state": 1},
        )
        self.assertEqual(self.report.arrays["recorded_positions_m"].shape, (3, 3))
        robots.check_recording(self.report, self.root, 4, {"robot.position": np.zeros(3)})
        self.assertEqual(
            (self.report.checks["recording_frame_inventory"], self.report.checks["recording_matches_state"]), (0, 0)
        )


class TestDatasets(unittest.TestCase):
    """Writer dataset checks."""

    def setUp(self) -> None:
        """Create a scratch report directory."""
        self.folder = tempfile.TemporaryDirectory()
        self.root = Path(self.folder.name)
        self.report = _Report(self.root)

    def tearDown(self) -> None:
        """Remove the scratch report directory."""
        self.folder.cleanup()

    def write_basic_writer(self, frames: int, cameras: int) -> None:
        """Write a two-annotator BasicWriter dataset with one valid depth pixel per frame."""
        for camera in range(cameras):
            for frame in range(frames):
                rgb = np.zeros((4, 4, 4), dtype=np.uint8)
                rgb[0, 0, 0] = 255
                folder = self.root / f"rp_{camera}"
                (folder / "rgb").mkdir(parents=True, exist_ok=True)
                (folder / "distance_to_camera").mkdir(parents=True, exist_ok=True)
                Image.fromarray(rgb).save(folder / "rgb" / f"rgb_{frame:04}.png")
                depth = np.full((4, 4), np.inf, dtype=np.float32)
                depth[0, 0] = 2.0
                np.save(folder / "distance_to_camera" / f"distance_to_camera_{frame:04}.npy", depth)

    def test_basic_writer_frames(self) -> None:
        """Every measured frame of every annotator and camera must be written."""
        self.write_basic_writer(3, 2)
        (self.root / "metadata.txt").write_text("")
        sdg.check_basic_writer_dataset(self.report, self.root, 3, 2, ["rgb", "distance_to_camera"])
        self.assertEqual(set(self.report.checks.values()), {1})
        self.assertEqual(self.report.metrics["camera_1_distance_to_camera_valid_fraction"], 1 / 16)
        sdg.check_basic_writer_dataset(self.report, self.root, 4, 2, ["rgb", "distance_to_camera"])
        self.assertEqual(self.report.checks["dataset_frames"], 0)
        with self.assertRaises(ValueError):
            sdg.check_basic_writer_dataset(self.report, self.root, 3, 2, ["thermal"])

    def test_cosmos_frames_and_visible_classes(self) -> None:
        """Cosmos modalities hold exactly one frame more than the measured frames and show a mapped class."""
        mapping = {"cube": [255, 0, 0, 255]}
        for kind in sdg.COSMOS_MODALITIES:
            folder = self.root / "clip_0000" / kind
            folder.mkdir(parents=True)
            for frame in range(4):
                image = np.zeros((4, 4, 4), dtype=np.uint8)
                image[0, 0] = mapping["cube"]
                Image.fromarray(image).save(folder / f"{kind}_{frame:04}.png")
        sdg.check_cosmos_dataset(self.report, self.root, 3, mapping)
        self.assertEqual(
            self.report.checks, {"dataset_frames": 1, "rgb_geometry_visible": 1, "segmentation_geometry_visible": 1}
        )
        self.assertEqual(self.report.metrics["dataset_frames_per_modality"], 4)
        # Four frames are one too many for two measured frames and one too few for four.
        for measured in (2, 4):
            self.report.checks.clear()
            sdg.check_cosmos_dataset(self.report, self.root, measured, mapping)
            self.assertEqual(self.report.checks, {"dataset_frames": 0})
        # A gap or a modality with a different length fails too.
        (self.root / "clip_0000" / "edges" / "edges_0001.png").unlink()
        sdg.check_cosmos_dataset(self.report, self.root, 3, mapping)
        self.assertEqual(self.report.checks["dataset_frames"], 0)

    def test_body_motion(self) -> None:
        """Bodies must move during measurement and render where PhysX has them, whatever the randomizer."""
        start = np.zeros((2, 3))
        moved = np.array([[0.0, 0.0, -0.5], [0.0, 0.0, 0.0]])
        sdg.check_body_motion(self.report, moved, start, moved + 1e-4)
        self.assertEqual(self.report.checks, {"bodies_moved": 1, "render_matches_physics": 1})
        self.assertEqual(self.report.arrays["body_position_m"].shape, (2, 3))
        sdg.check_body_motion(self.report, start, start, start + [0.0, 0.0, 0.01])
        self.assertEqual(self.report.checks, {"bodies_moved": 0, "render_matches_physics": 0})
        # Without rendered positions only the motion is checked.
        self.report.checks.clear()
        sdg.check_body_motion(self.report, moved, start)
        self.assertEqual(self.report.checks, {"bodies_moved": 1})

    def test_writer_frames(self) -> None:
        """Writer callbacks must equal the measured frames, and a writer must write something."""
        sdg.check_writer_frames(self.report, 10, 10)
        self.assertEqual(self.report.checks["writer_frames"], 1)
        sdg.check_writer_frames(self.report, 0, 0)
        self.assertEqual(self.report.checks["writer_frames"], 0)
        sdg.check_written_frames(self.report, "rgb", self.root, "rgb_*.png")
        self.assertEqual(self.report.checks["rgb_frames_written"], 0)


class TestCanonicalVariants(unittest.TestCase):
    """Each benchmark profile's canonical variants are the argument sets its CI tests run."""

    def test_profiles_match_premake_registrations(self) -> None:
        """Profiles and premake test registrations declare the same benchmark arguments."""
        repository = Path(__file__).resolve().parents[5]
        premake = repository / "premake5-tests.lua"
        profiles_path = repository / "source/extensions/isaacsim.benchmark.services/data/benchmark_profiles.json"
        if not premake.is_file() or not profiles_path.is_file():
            self.skipTest("Runs in the source tree, where premake5-tests.lua is available")
        text = premake.read_text()
        block = text[text.index("local function get_benchmark_tests()") :]
        block = block[: block.index("\nend")]
        registered: dict[str, list[str]] = {}
        for script, arguments in re.findall(r'"standalone_examples/benchmarks/([^"]+\.py)",\s*(?:"([^"]*)")?', block):
            registered.setdefault(script, []).append(arguments)
        profiles = json.loads(profiles_path.read_text())["profiles"]
        scripts = {
            "benchmark_camera": "benchmark_camera.py",
            "benchmark_mobility_gen_recording": "benchmark_mobility_gen_recording.py",
            "benchmark_o3dyn_robot": "benchmark_robots_o3dyn.py",
            "benchmark_physx_lidar": "benchmark_physx_lidar.py",
            "benchmark_robot_motion_cumotion_rmpflow": "benchmark_robot_motion_cumotion_rmpflow.py",
            "benchmark_robot_motion_lula_rmpflow": "benchmark_robot_motion_lula_rmpflow.py",
            "benchmark_robots_evobot": "benchmark_robots_evobot.py",
            "benchmark_robots_humanoid": "benchmark_robots_humanoid.py",
            "benchmark_robots_nova_carter": "benchmark_robots_nova_carter.py",
            "benchmark_robots_nova_carter_ros2": "benchmark_robots_nova_carter_ros2.py",
            "benchmark_robots_ur10": "benchmark_robots_ur10.py",
            "benchmark_rtx_lidar": "benchmark_rtx_lidar.py",
            "benchmark_rtx_lidar_ros2_metadata": "benchmark_rtx_lidar_ros2_pcl_metadata.py",
            "benchmark_rtx_radar": "benchmark_rtx_radar.py",
            "benchmark_scene_loading": "benchmark_scene_loading.py",
            "benchmark_sdg": "benchmark_sdg.py",
            "benchmark_sim_stability_nova_carter": "benchmark_sim_stability_nova_carter.py",
            "benchmark_single_view_depth_sensor": "benchmark_single_view_depth_sensor.py",
            "benchmark_workflow_manipulation_vision_cumotion": "workflows/benchmark_workflow_manipulation_vision_cumotion.py",
            "benchmark_workflow_sdg_cosmos_writer": "workflows/benchmark_workflow_sdg_cosmos_writer.py",
            "benchmark_workflow_sdg_physics_randomization": "workflows/benchmark_workflow_sdg_physics_randomization.py",
        }
        for name, profile in profiles.items():
            with self.subTest(profile=name):
                expected = registered.get(scripts.get(name, ""), [])
                self.assertEqual(sorted(profile.get("variants", {}).values()), sorted(expected))


class TestShippedReferences(unittest.TestCase):
    """The shipped references are valid, belong to declared variants, and cover every canonical variant."""

    def test_references_cover_the_canonical_variants(self) -> None:
        """Every reference validates and names its directory; every declared variant has a reference."""
        repository = Path(__file__).resolve().parents[5]
        services = repository / "source/extensions/isaacsim.benchmark.services"
        if not services.is_dir():
            self.skipTest("Runs in the source tree, where the benchmark profiles are available")
        spec = importlib.util.spec_from_file_location(
            "validation_references", services / "isaacsim/benchmark/services/validation_references.py"
        )
        references = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(references)
        profiles = json.loads((services / "data/benchmark_profiles.json").read_text())["profiles"]
        root = Path(__file__).resolve().parents[2] / "references"
        found: dict[str, set[str]] = {}
        for path in sorted(root.glob(f"*/*/{references.REFERENCE_FILE}")):
            with self.subTest(reference=str(path.relative_to(root))):
                reference = json.loads(path.read_text())
                references.validate_reference(reference)
                self.assertEqual(path.parent.parent.name, reference["benchmark_id"])
                self.assertEqual(path.parent.name, reference["variant"])
                images = {e["expected"] for e in reference["expectations"].values() if e["kind"] == "rgb"}
                self.assertEqual({file.name for file in path.parent.glob("*.png")}, images)
                found.setdefault(reference["benchmark_id"], set()).add(reference["variant"])

        def parts(profile: dict, variant: str) -> list:
            names = profile.get("reference_parts", {}).get(variant, [None])
            if variant not in profile.get("render_sharing_split", {}):
                return names
            # The declared render-sharing exception: alone and shared references, each stating why.
            return [f"{name}_{part}" if name else part for name in names for part in references.SHARING_PARTS]

        expected = {
            name: {
                references.reference_name(variant, part)
                for variant in profile.get("variants", {})
                for part in parts(profile, variant)
            }
            for name, profile in profiles.items()
        }
        # Profiles without canonical variants (not run in CI) have no references.
        for name in sorted(set(expected) | set(found)):
            with self.subTest(profile=name):
                self.assertEqual(found.get(name, set()), expected.get(name, set()))
                checks = profiles.get(name, {}).get("validation_checks", [])
                split = profiles.get(name, {}).get("render_sharing_split", {})
                for path in sorted((root / name).glob(f"*/{references.REFERENCE_FILE}")):
                    reference = json.loads(path.read_text())
                    names = reference["expectations"]
                    for variant, reason in split.items():
                        split_names = {
                            references.reference_name(variant, part) for part in parts(profiles[name], variant)
                        }
                        if path.parent.name in split_names:
                            self.assertEqual(reference.get("note"), reason, f"{path} must state the split")
                    for check in checks:
                        pattern = references.CHECK_FEATURES.get(check)
                        if pattern:
                            self.assertTrue(
                                any(re.search(pattern, item) for item in names), f"{path} does not cover {check}"
                            )


if __name__ == "__main__":
    # The sample-test runner appends Kit arguments such as --no-window; unittest must not parse them.
    result = unittest.main(argv=[sys.argv[0]], exit=False).result
    sys.exit(0 if result.wasSuccessful() else 1)
