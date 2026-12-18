# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verifies core annotator OmniGraph nodes for time reads and image data conversions. Covers no-op execution, render time outputs, RGBA-to-RGB conversion, and depth-to-point-cloud conversion."""

import ctypes
import time

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.graph.core as og
import omni.kit.test
import omni.replicator.core as rep
from isaacsim.core.experimental.objects import GroundPlane
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import _simulation_manager


class TestAnnotators(omni.kit.test.AsyncTestCase):
    """Exercise annotator nodes against a simple lit render product."""

    async def setUp(self) -> None:
        """Set up  test environment, to be torn down when done."""
        await omni.usd.get_context().new_stage_async()
        self._render_product_path = prim_utils.get_prim_path(ViewportManager.get_render_product())

        GroundPlane("/World/ground_plane")
        stage_utils.define_prim("/DistantLight", "DistantLight")

        ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=[-6, 0, 6.5], target=[-6, 0, -1])
        await app_utils.update_app_async()

    # ----------------------------------------------------------------------
    async def tearDown(self) -> None:
        """Leave annotator cleanup to each test after detaching from the render product."""

    # ----------------------------------------------------------------------
    async def test_noop(self) -> None:
        """Verify the no-op annotator can attach, tick during playback, and detach cleanly."""
        annotator = rep.AnnotatorRegistry.get_annotator("IsaacNoop")
        annotator.attach([self._render_product_path])
        app_utils.play()
        await app_utils.update_app_async(steps=2)
        annotator.detach()

    # async def test_read_camera_info(self):
    #     annotator = rep.AnnotatorRegistry.get_annotator("IsaacReadCameraInfo")
    #     annotator.attach([self._render_product_path])
    #     app_utils.play()
    #     await app_utils.update_app_async(steps=2)
    #     data = annotator.get_data()
    #     # print(data)
    #     self.assertAlmostEqual(data["focalLength"], 18.14756202697754)
    #     annotator.detach()

    async def test_read_times(self) -> None:
        """Verify simulation and system time annotators report the rendered frame time."""
        annotator_read_sim_time = rep.AnnotatorRegistry.get_annotator("IsaacReadSimulationTime")
        annotator_read_sim_time.initialize(resetOnStop=True)
        annotator_read_sim_time.attach([self._render_product_path])
        annotator_read_system_time = rep.AnnotatorRegistry.get_annotator("IsaacReadSystemTime")
        annotator_read_system_time.attach([self._render_product_path])
        fabric_time_annotator = rep.AnnotatorRegistry.get_annotator("ReferenceTime")
        fabric_time_annotator.attach([self._render_product_path])

        # Testing that reset on stop works
        app_utils.play()
        await app_utils.update_app_async()
        app_utils.stop()
        await app_utils.update_app_async()
        app_utils.play()
        await app_utils.update_app_async(steps=10)
        fabric_time_data = fabric_time_annotator.get_data()
        data_read_sim_time = annotator_read_sim_time.get_data()
        data_read_system_time = annotator_read_system_time.get_data()

        sim_manager_iface = _simulation_manager.acquire_simulation_manager_interface()
        reference_time = (fabric_time_data["referenceTimeNumerator"], fabric_time_data["referenceTimeDenominator"])
        expected_sim_time = sim_manager_iface.get_simulation_time_at_time(reference_time)

        # The annotator sim time and get_simulation_time_at_time both correspond
        # to the same rendered frame, which may lag behind get_simulation_time()
        # due to render pipeline latency under multi-tick rendering.
        self.assertGreater(expected_sim_time, 0.0)
        self.assertAlmostEqual(data_read_sim_time["simulationTime"], expected_sim_time)
        self.assertAlmostEqual(data_read_system_time["systemTime"], time.time(), delta=0.5)
        annotator_read_sim_time.detach()
        annotator_read_system_time.detach()
        fabric_time_annotator.detach()

    async def test_convert_rgba_to_rgb(self) -> None:
        """Verify the RGBA-to-RGB annotator emits bright RGB data for the rendered scene."""
        import omni.syntheticdata._syntheticdata as sd

        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
        annotator = rep.AnnotatorRegistry.get_annotator(rv + "IsaacConvertRGBAToRGB")
        annotator.attach([self._render_product_path])

        app_utils.play()
        await app_utils.update_app_async(steps=10)
        data = annotator.get_data()
        self.assertTrue(np.all(data["data"] > 150))
        annotator.detach()

    async def test_convert_rgba_to_rgb_skips_empty_frames(self) -> None:
        """Skip missing frames, clear stale output, and resume downstream execution on the next valid frame."""
        rgba = np.array([255, 0, 0, 255], dtype=np.uint8)
        keys = og.Controller.Keys
        graph, (impulse, convert, counter), _, _ = og.Controller.edit(
            {"graph_path": "/TestRgb", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("Impulse", "omni.graph.action.OnImpulseEvent"),
                    ("Convert", "isaacsim.core.nodes.IsaacConvertRGBAToRGB"),
                    ("Counter", "omni.graph.action.Counter"),
                ],
                keys.CONNECT: [
                    ("Impulse.outputs:execOut", "Convert.inputs:execIn"),
                    ("Convert.outputs:execOut", "Counter.inputs:execIn"),
                ],
                keys.SET_VALUES: [("Impulse.inputs:onlyPlayback", False), ("Convert.inputs:bufferSize", rgba.nbytes)],
            },
        )
        pointer = rgba.ctypes.data
        for width, height, data_ptr, expected_count in (
            (0, 0, 0, 0),
            (1, 1, pointer, 1),
            (0, 1, pointer, 1),
            (1, 0, pointer, 1),
            (1, 1, 0, 1),
            (1, 1, pointer, 2),
        ):
            with self.subTest(width=width, height=height, data_ptr=data_ptr):
                convert.get_attribute("inputs:width").set(width)
                convert.get_attribute("inputs:height").set(height)
                convert.get_attribute("inputs:dataPtr").set(data_ptr)
                impulse.get_attribute("state:enableImpulse").set(True)
                await og.Controller.evaluate(graph)
                self.assertEqual(counter.get_attribute("outputs:count").get(), expected_count)
                for name in ("width", "height", "dataPtr", "bufferSize"):
                    expected = convert.get_attribute(f"inputs:{name}").get() if width and height and data_ptr else 0
                    self.assertEqual(convert.get_attribute(f"outputs:{name}").get(), expected, name)

    async def test_convert_rgba_to_yuv(self) -> None:
        """Verify chroma packing on a known RGBA frame, including an odd-sized NV24 frame."""
        # The left 2x2 block contains red, green, blue and white. The right block is solid red.
        red, green, blue, white = (255, 0, 0, 0), (0, 255, 0, 0), (0, 0, 255, 255), (255, 255, 255, 255)
        rgba = np.array([[red, green, red, red], [blue, white, red, red]], dtype=np.uint8)
        keys = og.Controller.Keys
        graph, _, _, _ = og.Controller.edit(
            {"graph_path": "/TestYuv", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("Impulse", "omni.graph.action.OnImpulseEvent"),
                    ("Convert", "isaacsim.core.nodes.IsaacConvertRGBAToYUV"),
                ],
                keys.CONNECT: [("Impulse.outputs:execOut", "Convert.inputs:execIn")],
                keys.SET_VALUES: [
                    ("Impulse.inputs:onlyPlayback", False),
                    ("Convert.inputs:dataPtr", rgba.ctypes.data),
                    ("Convert.inputs:bufferSize", rgba.nbytes),
                    ("Convert.inputs:width", 4),
                    ("Convert.inputs:height", 2),
                ],
            },
        )
        inputs = "/TestYuv/Convert.inputs:"
        outputs = "/TestYuv/Convert.outputs:"
        luma = [82, 144, 82, 82, 41, 235, 82, 82]
        for encoding, width, height, expected in (
            ("nv12", 4, 2, luma + [128, 128, 90, 240]),
            ("nv21", 4, 2, luma + [128, 128, 240, 90]),
            ("nv24", 3, 1, [82, 144, 82, 90, 240, 54, 34, 90, 240]),
        ):
            with self.subTest(encoding=encoding):
                og.Controller.attribute(inputs + "outputEncoding").set(encoding)
                og.Controller.attribute(inputs + "width").set(width)
                og.Controller.attribute(inputs + "height").set(height)
                og.Controller.attribute(inputs + "bufferSize").set(width * height * 4)
                og.Controller.attribute("/TestYuv/Impulse.state:enableImpulse").set(True)
                await og.Controller.evaluate(graph)
                size = og.Controller.get(outputs + "bufferSize")
                pointer = og.Controller.get(outputs + "dataPtr")
                self.assertEqual(og.Controller.get(outputs + "encoding"), encoding)
                self.assertEqual(og.Controller.get(outputs + "width"), width)
                self.assertEqual(og.Controller.get(outputs + "height"), height)
                self.assertEqual(list(og.Controller.get(outputs + "dataShape")), [len(expected) // width, width])
                self.assertEqual(size, len(expected))
                self.assertTrue(pointer)
                self.assertEqual(ctypes.string_at(pointer, size), bytes(expected))

    async def test_yuv_render_product_readback(self) -> None:
        """Check CUDA texture conversion and both planes of all three render-product annotators."""
        product = rep.create.render_product("/OmniverseKit_Persp", (128, 64))
        annotators = {
            encoding: rep.AnnotatorRegistry.get_annotator("LdrColorSDIsaacConvertRGBATo" + encoding)
            for encoding in ("NV12", "NV21", "NV24")
        }
        try:
            for annotator in annotators.values():
                annotator.attach([product.path])
            app_utils.play()
            await app_utils.update_app_async(steps=10)
            frames = {encoding: annotator.get_data()["data"] for encoding, annotator in annotators.items()}
            for encoding, frame in frames.items():
                with self.subTest(encoding=encoding):
                    self.assertEqual(frame.shape, (192 if encoding == "NV24" else 96, 128))
                    self.assertEqual(frame.dtype, np.uint8)
                    self.assertTrue(np.all((frame[:64] >= 16) & (frame[:64] <= 235)))
                    self.assertTrue(np.all((frame[64:] >= 16) & (frame[64:] <= 240)))
                    np.testing.assert_array_equal(frame[:64], frames["NV12"][:64])
            np.testing.assert_array_equal(frames["NV21"][64:, ::2], frames["NV12"][64:, 1::2])
            np.testing.assert_array_equal(frames["NV21"][64:, 1::2], frames["NV12"][64:, ::2])
        finally:
            for annotator in annotators.values():
                annotator.detach()
            product.destroy()

    async def test_camera_image_annotator_frame_skip(self) -> None:
        """Count RGB, NV12 and depth executions on a shared viewport with independent simulation gates."""
        annotators = []
        counters = []
        try:
            for name in (
                "LdrColorSDIsaacConvertRGBAToRGB",
                "LdrColorSDIsaacConvertRGBAToNV12",
                "DistanceToImagePlaneSDIsaacPassthroughImagePtr",
            ):
                annotator = rep.AnnotatorRegistry.get_annotator(name)
                annotator.attach([self._render_product_path])
                annotators.append(annotator)
                node = annotator.get_node()
                counter = og.Controller.create_node(
                    f"{node.get_graph().get_path_to_graph()}/{name}Counter", "omni.graph.action.Counter"
                )
                og.Controller.connect(node.get_attribute("outputs:execOut"), counter.get_attribute("inputs:execIn"))
                counters.append(counter.get_attribute("outputs:count"))
            omni.syntheticdata.SyntheticData.Get().set_node_attributes(
                "LdrColorSDIsaacSimulationGate", {"inputs:step": 3}, self._render_product_path
            )
            app_utils.play()
            await app_utils.update_app_async(steps=12)
            initial = [counter.get() for counter in counters]
            await app_utils.update_app_async(steps=30)
            rgb, nv12, depth = [counter.get() - baseline for counter, baseline in zip(counters, initial)]
            self.assertGreater(rgb, 0)
            self.assertEqual(rgb, nv12)
            self.assertAlmostEqual(3 * rgb, depth, delta=2)
        finally:
            for annotator in annotators:
                annotator.detach()

    async def test_convert_depth_to_point_cloud(self) -> None:
        """Verify the depth-to-point-cloud annotator emits nonzero 3D points."""
        import omni.syntheticdata._syntheticdata as sd

        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.DistanceToImagePlane.name)
        annotator = rep.AnnotatorRegistry.get_annotator(rv + "IsaacConvertDepthToPointCloud")
        annotator.attach([self._render_product_path])

        app_utils.play()
        await app_utils.update_app_async(steps=10)
        data = annotator.get_data()
        self.assertTrue(np.all(np.linalg.norm(data["data"], axis=1) > 0))
        annotator.detach()
