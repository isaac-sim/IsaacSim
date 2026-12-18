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

"""Verify RTX point-cloud conversion and zero placeholders for invalid lidar returns."""

import ctypes
import struct
from typing import Any

import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.graph.core as og
import omni.kit.test
import omni.replicator.core as rep
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data
from isaacsim.sensors.experimental.rtx.tests.common import create_sarcophagus
from omni.replicator.core import Writer, WriterRegistry

COLLECTION_SECONDS = 3.0
ABS_TOL = 1e-4


class TestIsaacExtractRTXSensorPointCloud(omni.kit.test.AsyncTestCase):
    """Test the OgnIsaacExtractRTXSensorPointCloud node with SPHERICAL and CARTESIAN outputs."""

    # ------------------------------------------------------------------
    # Writer
    # ------------------------------------------------------------------

    class _PointCloudTestWriter(Writer):
        """Writer that validates extracted point cloud against raw GMO each frame.

        Args:
            test_instance: Test case used for assertions.
            coords_type: Coordinate type expected in the GMO buffer.
        """

        def __init__(self, test_instance: Any = None, coords_type: Any = None) -> None:
            self.data_structure = "renderProduct"
            self.annotators = [
                rep.annotators.get("GenericModelOutput"),
                rep.annotators.get("IsaacExtractRTXSensorPointCloud"),
            ]
            self._test = test_instance
            self._coords_type = coords_type
            self.num_empty_frames = 0
            self.valid_frame_count = 0

        def write(self, data: Any) -> None:
            if "renderProducts" not in data:
                return
            for _rp_name, rp_data in data["renderProducts"].items():
                gmo_raw = rp_data.get("GenericModelOutput")
                if isinstance(gmo_raw, dict):
                    gmo_raw = gmo_raw.get("data")

                pc_raw = rp_data.get("IsaacExtractRTXSensorPointCloud")
                if isinstance(pc_raw, dict):
                    pc_data = pc_raw.get("data")
                    pc_buffer_size = pc_raw.get("bufferSize", 0)
                else:
                    pc_data = pc_raw
                    pc_buffer_size = 0

                if gmo_raw is None or pc_data is None:
                    self.num_empty_frames += 1
                    return

                gmo = parse_generic_model_output_data(gmo_raw)
                if gmo.numElements == 0:
                    self.num_empty_frames += 1
                    return

                self.valid_frame_count += 1

                n = gmo.numElements
                t = self._test

                # Reshape extracted point cloud to (N, 3)
                if hasattr(pc_data, "numpy"):
                    pc_np = pc_data.numpy()
                elif isinstance(pc_data, np.ndarray):
                    pc_np = pc_data
                else:
                    t.fail(f"Unexpected point-cloud data type: {type(pc_data)}")
                pc_points = pc_np.reshape(-1, 3)[:n]

                t.assertEqual(pc_points.shape[0], n, f"Point count mismatch: {pc_points.shape[0]} != {n}")

                if self._coords_type == "SPHERICAL":
                    self._validate_spherical_to_cartesian(gmo, pc_points, n)
                elif self._coords_type == "CARTESIAN":
                    self._validate_cartesian_passthrough(gmo, pc_points, n)

        def _validate_spherical_to_cartesian(self, gmo: Any, pc_points: Any, n: Any) -> None:
            """Validate the node's spherical-to-Cartesian conversion against reference.

            Args:
                gmo: GenericModelOutput buffer with spherical coordinate arrays.
                pc_points: Cartesian point cloud produced by the annotator.
                n: Number of points to validate.
            """
            az = np.ctypeslib.as_array(gmo.x, shape=(n,)).copy()
            el = np.ctypeslib.as_array(gmo.y, shape=(n,)).copy()
            dist = np.ctypeslib.as_array(gmo.z, shape=(n,)).copy()

            az_rad = np.deg2rad(az)
            el_rad = np.deg2rad(el)
            rxy = dist * np.cos(el_rad)
            expected_x = rxy * np.cos(az_rad)
            expected_y = rxy * np.sin(az_rad)
            expected_z = dist * np.sin(el_rad)

            mask = (dist < 1e-6) | ((gmo.flags & (1 << 6)) == 0)
            expected_x[mask] = 0.0
            expected_y[mask] = 0.0
            expected_z[mask] = 0.0

            np.testing.assert_allclose(pc_points[:, 0], expected_x, atol=ABS_TOL, err_msg="X mismatch")
            np.testing.assert_allclose(pc_points[:, 1], expected_y, atol=ABS_TOL, err_msg="Y mismatch")
            np.testing.assert_allclose(pc_points[:, 2], expected_z, atol=ABS_TOL, err_msg="Z mismatch")

        def _validate_cartesian_passthrough(self, gmo: Any, pc_points: Any, n: Any) -> None:
            """Validate valid Cartesian coordinates and zero invalid-return placeholders.

            Args:
                gmo: GenericModelOutput buffer with Cartesian coordinate arrays.
                pc_points: Cartesian point cloud produced by the annotator.
                n: Number of points expected in the cloud.
            """
            self._test.assertEqual(pc_points.shape[0], n)
            x = np.ctypeslib.as_array(gmo.x, shape=(n,)).copy()
            y = np.ctypeslib.as_array(gmo.y, shape=(n,)).copy()
            z = np.ctypeslib.as_array(gmo.z, shape=(n,)).copy()
            invalid = (gmo.flags & (1 << 6)) == 0
            x[invalid] = 0.0
            y[invalid] = 0.0
            z[invalid] = 0.0
            np.testing.assert_allclose(pc_points[:, 0], x, atol=ABS_TOL, err_msg="X mismatch (cartesian passthrough)")
            np.testing.assert_allclose(pc_points[:, 1], y, atol=ABS_TOL, err_msg="Y mismatch (cartesian passthrough)")
            np.testing.assert_allclose(pc_points[:, 2], z, atol=ABS_TOL, err_msg="Z mismatch (cartesian passthrough)")

    # ------------------------------------------------------------------
    # Test lifecycle
    # ------------------------------------------------------------------

    _writer_registered = False

    async def setUp(self) -> None:
        """Register the custom writer that compares GMO and point-cloud annotator output."""
        super().setUp()
        if not TestIsaacExtractRTXSensorPointCloud._writer_registered:
            WriterRegistry.register(TestIsaacExtractRTXSensorPointCloud._PointCloudTestWriter)
            TestIsaacExtractRTXSensorPointCloud._writer_registered = True

    async def tearDown(self) -> None:
        """Run the base async-test cleanup after point-cloud writer assertions."""
        super().tearDown()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    async def _run_sensor_test(self, coords_type: str) -> None:
        """Create a lidar, attach the comparison writer, and run simulation.

        Args:
            coords_type: Coordinate type used by the lidar output.
        """
        await stage_utils.create_new_stage_async()
        await ViewportManager.wait_for_viewport_async()

        create_sarcophagus()

        lidar = Lidar.create(
            "/World/lidar",
            config="Example_Rotary",
            attributes={
                "omni:sensor:Core:elementsCoordsType": coords_type,
            },
            aux_output_level="BASIC",
        )
        sensor = LidarSensor(lidar, annotators=["generic-model-output"])
        writer = sensor.attach_writer(
            "_PointCloudTestWriter",
            test_instance=self,
            coords_type=coords_type,
        )

        timeline = omni.timeline.get_timeline_interface()
        total_frames = int(COLLECTION_SECONDS * 60)
        timeline.set_end_time(COLLECTION_SECONDS + 1.0)
        timeline.play()
        for _ in range(total_frames):
            await omni.kit.app.get_app().next_update_async()
        timeline.stop()

        self.assertGreater(writer.valid_frame_count, 0, f"No valid frames (coords_type={coords_type})")

        del sensor
        await omni.kit.app.get_app().next_update_async()

    # ------------------------------------------------------------------
    # Tests
    # ------------------------------------------------------------------

    async def test_spherical_to_cartesian(self) -> None:
        """Node correctly converts spherical GMO data to Cartesian each frame."""
        await self._run_sensor_test("SPHERICAL")

    async def test_cartesian_passthrough(self) -> None:
        """Node handles Cartesian GMO data each frame."""
        await self._run_sensor_test("CARTESIAN")

    async def test_invalid_lidar_returns(self) -> None:
        """Zero invalid XYZ in place in the scan layout, preserving valid data and metadata."""
        await stage_utils.create_new_stage_async()
        # GMO v1: packed 264-byte header, then time, x/y/z/scalar, flags, and alignment padding.
        raw = np.zeros(352, dtype=np.uint8)
        struct.pack_into("<IIIIQI", raw, 0, 0x4E474D4F, 1, 0, 0, len(raw), 4)
        struct.pack_into("<Q", raw, 40, 1000)  # Scan timestamp in ns.
        offsets = np.ndarray(4, dtype=np.int32, buffer=raw, offset=264)
        offsets[:] = [0, 10, 20, 30]
        coordinates = np.ndarray((3, 4), dtype=np.float32, buffer=raw, offset=280)
        intensity = np.ndarray(4, dtype=np.float32, buffer=raw, offset=328)
        intensity[:] = [0.25, 0.5, 0.75, 1.0]
        flags = raw[344:348]
        keys = og.Controller.Keys
        og.Controller.edit(
            {"graph_path": "/ExtractPointCloud", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("Impulse", "omni.graph.action.OnImpulseEvent"),
                    ("Extract", "isaacsim.sensors.rtx.nodes.OgnIsaacExtractRTXSensorPointCloud"),
                ],
                keys.CONNECT: [("Impulse.outputs:execOut", "Extract.inputs:exec")],
                keys.SET_VALUES: [("Extract.inputs:dataPtr", raw.ctypes.data)],
            },
        )

        def output(name: str) -> Any:
            return og.Controller.attribute(f"/ExtractPointCloud/Extract.outputs:{name}").get()

        timeline = omni.timeline.get_timeline_interface()
        self.addCleanup(timeline.stop)
        timeline.play()
        await omni.kit.app.get_app().next_update_async()

        for modality in (1, 2):  # LIDAR, RADAR: radar output must remain unchanged.
            struct.pack_into("<I", raw, 204, modality)
            for spherical in (False, True):
                struct.pack_into("<I", raw, 48, int(spherical))
                if spherical:
                    coordinates[:] = [[0, 90, 180, 270], [0, 30, -30, 45], [5, 10, 15, 20]]
                    az, el = np.deg2rad(coordinates[:2])
                    distance = coordinates[2]
                    reference = np.column_stack(
                        (distance * np.cos(el) * np.cos(az), distance * np.cos(el) * np.sin(az), distance * np.sin(el))
                    )
                else:
                    coordinates[:] = np.arange(1, 13, dtype=np.float32).reshape(4, 3).T
                    reference = coordinates.T.copy()
                for valid in ([1, 0, 1, 0], [0, 1, 0, 1], [0, 0, 0, 0], [1, 1, 1, 1]):
                    with self.subTest(modality=modality, spherical=spherical, valid=valid):
                        valid = np.array(valid, dtype=bool)
                        flags[:] = valid.astype(np.uint8) * (1 << 6)  # ElementFlags::VALID
                        source = coordinates.copy()
                        og.Controller.attribute("/ExtractPointCloud/Impulse.state:enableImpulse").set(True)
                        await omni.kit.app.get_app().next_update_async()
                        self.assertEqual((output("width"), output("height"), output("bufferSize")), (4, 1, 48))
                        points = np.ctypeslib.as_array((ctypes.c_float * 12).from_address(output("dataPtr"))).reshape(
                            4, 3
                        )
                        expected = reference.copy()
                        if modality == 1:
                            expected[~valid] = 0.0
                            np.testing.assert_array_equal(points[~valid], 0.0)
                        np.testing.assert_allclose(points, expected, atol=ABS_TOL)
                        np.testing.assert_array_equal(coordinates, source)
                        np.testing.assert_array_equal(
                            np.ctypeslib.as_array((ctypes.c_float * 4).from_address(output("intensityPtr"))), intensity
                        )
                        np.testing.assert_array_equal(
                            np.ctypeslib.as_array((ctypes.c_uint64 * 4).from_address(output("timestampPtr"))),
                            1000 + offsets,
                        )

        og.Controller.attribute("/ExtractPointCloud/Extract.inputs:dataPtr").set(0)
        og.Controller.attribute("/ExtractPointCloud/Impulse.state:enableImpulse").set(True)
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual((output("dataPtr"), output("width"), output("intensityPtr")), (0, 0, 0))
