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

"""Paused end-state capture: sensor descriptions, the state guard, camera outputs, and robot endpoints."""

from __future__ import annotations

import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np
import omni.kit.app
import omni.kit.test
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from isaacsim.benchmark.services import validation_capture as capture
from isaacsim.benchmark.services.validation_report import ValidationReport
from pxr import Gf, UsdGeom


class _Values:
    """Array value with the ``numpy()`` accessor of tensor-backed views."""

    def __init__(self, values: object) -> None:
        self.values = np.asarray(values, dtype=np.float32)

    def numpy(self) -> np.ndarray:
        return self.values


class _Articulations:
    """Two wheeled robots facing +y, as an articulation view would report them."""

    def __len__(self) -> int:
        return 2

    def get_world_poses(self) -> tuple[_Values, _Values]:
        half = np.sqrt(0.5)
        return _Values([[0, 0, 0], [1, 0, 0]]), _Values([[half, 0, 0, half]] * 2)

    def get_velocities(self) -> tuple[_Values, _Values]:
        return _Values(np.zeros((2, 3))), _Values(np.zeros((2, 3)))

    def get_dof_positions(self) -> _Values:
        return _Values(np.zeros((2, 2)))

    def get_dof_velocities(self, dof_indices: object = None) -> _Values:
        return _Values([[4.0, 5.0], [5.0, 5.0]] if dof_indices is not None else np.zeros((2, 2)))

    def get_dof_indices(self, names: list[str]) -> list[int]:
        return list(range(len(names)))


class TestValidationCapture(omni.kit.test.AsyncTestCase):
    """Captures run on the retained state and fail loudly if they would advance it."""

    async def setUp(self) -> None:
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        self.folder = tempfile.TemporaryDirectory()
        self.report = ValidationReport("benchmark_test", {}, Path(self.folder.name))
        self.timeline = omni.timeline.get_timeline_interface()

    async def tearDown(self) -> None:
        self.timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        self.folder.cleanup()

    async def make_camera_product(self) -> str:
        cube = UsdGeom.Cube.Define(self.stage, "/World/Cube")
        cube.CreateSizeAttr(2.0)
        camera = UsdGeom.Camera.Define(self.stage, "/World/Camera")
        UsdGeom.Xformable(camera).AddTranslateOp().Set(Gf.Vec3d(0, 0, 8))
        product = rep.create.render_product("/World/Camera", (64, 48))
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        return product.path

    async def test_descriptions_detect_moved_sensors(self) -> None:
        path = await self.make_camera_product()
        loading = capture.describe_product(self.stage, path)
        self.assertEqual((loading["sensor"], loading["resolution"]), ("/World/Camera", [64, 48]))
        self.assertEqual(len(loading["calibration"]), 5)
        anchored = capture.describe_product(self.stage, path, "/World/Cube")
        self.assertEqual(anchored["transform"][12:15], [0.0, 0.0, 8.0])
        capture.check_products(self.report, self.stage, [loading])
        UsdGeom.Xformable(self.stage.GetPrimAtPath("/World/Camera")).GetOrderedXformOps()[0].Set(Gf.Vec3d(0, 0, 9))
        capture.check_products(self.report, self.stage, [loading])
        self.assertEqual([check["status"] for check in self.report.checks], [1, 0])
        moved = dict(loading, transform=[value + 1e-6 for value in loading["transform"]])
        self.assertTrue(capture.descriptions_match(moved, loading))
        self.assertFalse(capture.descriptions_match(dict(loading, sensor_type="OmniLidar"), loading))

    async def test_session_pauses_and_rejects_advancing(self) -> None:
        self.timeline.play()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        session = capture.CaptureSession(self.report)
        self.assertFalse(self.timeline.is_playing())
        self.assertEqual(self.report.metrics["benchmark_end_sim_time_s"], session.end_time)
        self.timeline.set_current_time(session.end_time + 1.0)
        self.timeline.commit()
        with self.assertRaises(RuntimeError):
            session.check_unchanged()
        session.close()

    async def test_copy_writer_waits_for_complete_outputs(self) -> None:
        # Paused captures step the orchestrator synchronously, which only standalone benchmark
        # processes may do; the benchmark jobs exercise the capture loop itself.
        writer = capture._make_writer([("rgb", {}), ("instance_id_segmentation", {"colorize": False})])
        image = np.ones((2, 2, 4), dtype=np.uint8)
        ids = np.zeros((2, 2), dtype=np.uint32)
        unlabeled = {"rgb": {"data": image}, "instance_id_segmentation": {"data": ids, "idToLabels": {}}}
        writer.write({"renderProducts": {"/Render/A": unlabeled}})
        self.assertIsNone(writer.payload)
        labeled = {"rgb": {"data": image}, "instance_id_segmentation": {"data": ids, "idToLabels": {"0": "/World/A"}}}
        writer.write({"renderProducts": {"/Render/A": labeled}})
        image[:] = 0
        self.assertEqual(int(writer.payload["rgb"]["data"].sum()), 16)
        self.assertEqual(writer.payload["instance_id_segmentation"]["idToLabels"], {"0": "/World/A"})

    async def test_time_driven_cameras_are_rejected(self) -> None:
        with capture.CaptureSession(self.report) as session, self.assertRaises(ValueError):
            capture.capture_images(self.report, session, [{"path": "/Render/A", "rate_hz": 30.0}], rgb=True)

    async def test_point_clouds_settle_without_waiting_for_render(self) -> None:
        # A held lidar renders no new frame, so the paused updates must not wait for one. The orchestrator step
        # and the scan reads are replaced: only standalone benchmark processes may step synchronously.
        session = SimpleNamespace(end_time=1.0, expired=False, updates=0, check_unchanged=lambda: None)
        scan = {
            "count": 3,
            "frame_end_ns": 950_000_000,
            "timestamp_ns": 900_000_000,
            "spherical": False,
            "returns": np.array([[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]], dtype=np.float32),
        }
        # The retained scan arrives one update after the probe attaches, then stays.
        reads = iter([None, scan, scan, scan, scan])
        probe = SimpleNamespace(attach=lambda paths: None, detach=lambda: None)
        with (
            mock.patch.object(rep.AnnotatorRegistry, "get_annotator", return_value=probe),
            mock.patch.object(rep.orchestrator, "step") as step,
            mock.patch.object(capture, "_read_scan", side_effect=lambda annotator: next(reads)),
        ):
            capture.capture_point_clouds(self.report, session, [{"path": "/Render/Lidar", "rate_hz": 10.0}])
        self.assertTrue(step.call_args_list)
        self.assertTrue(all(call.kwargs.get("wait_for_render") is False for call in step.call_args_list))
        self.assertEqual(session.updates, step.call_count)
        checks = {check["name"]: check["status"] for check in self.report.checks}
        self.assertEqual(checks["product_0_scan_at_end"], 1)
        self.assertEqual(checks["product_0_nonempty_returns"], 1)
        self.assertEqual(self.report.metrics["product_0_return_count"], 3)

    async def test_articulation_endpoints(self) -> None:
        capture.collect_articulation_endpoints(self.report, _Articulations(), 2, ["left", "right"], [5.0, 5.0])
        self.assertEqual(
            [(check["name"], check["status"]) for check in self.report.checks],
            [("robot_count", 1), ("endpoint_state_finite", 1)],
        )
        heading = np.load(self.report.directory / "robot_0_heading_rad.npy")
        self.assertAlmostEqual(float(heading[0]), np.pi / 2, places=6)
        self.assertEqual(self.report.metrics["robot_0_wheel_tracking_error_max_radps"], 1.0)
        self.assertEqual(self.report.metrics["robot_1_wheel_tracking_error_max_radps"], 0.0)
        capture.collect_articulation_endpoints(self.report, _Articulations(), 3)
        self.assertEqual(self.report.checks[-2]["status"], 0)

    async def test_robot_endpoints_flag_nonfinite_state(self) -> None:
        robot = SimpleNamespace(
            get_world_pose=lambda: (np.array([0.0, 0.0, np.nan]), np.array([1.0, 0.0, 0.0, 0.0])),
            get_joint_positions=lambda: np.zeros(2),
            get_joint_velocities=lambda: np.zeros(2),
            get_linear_velocity=lambda: np.zeros(3),
            get_angular_velocity=lambda: np.zeros(3),
        )
        capture.collect_robot_endpoints(self.report, [robot], 1)
        self.assertEqual(
            self.report.checks[-1],
            {"name": "endpoint_state_finite", "status": 0, "reason": "Empty or nonfinite robot state"},
        )
