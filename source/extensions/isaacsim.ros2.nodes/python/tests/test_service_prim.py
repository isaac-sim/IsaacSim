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

"""Verifies ROS 2 prim services for listing prims, reading attributes, and setting prim attributes."""

import json
import time
import uuid
from collections.abc import Callable
from typing import Any

import numpy as np
import omni.graph.core as og
import omni.kit.test
import omni.usd
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase
from pxr import Sdf


class TestRos2ServicePrim(ROS2TestCase):
    """Verify ROS 2 prim service operations against USD stage data."""

    async def setUp(self) -> None:
        """Create a fresh stage for prim service operation tests."""
        await super().setUp()
        await stage_utils.create_new_stage_async()
        self._service_namespace = f"/prim_service_{uuid.uuid4().hex}"

    async def tearDown(self) -> None:
        """Run shared ROS 2 cleanup after prim service tests."""
        await super().tearDown()

    async def _wait_for_ros_condition(
        self, condition: Callable[[], bool], spin: Callable[[], None], failure_message: str
    ) -> None:
        """Advance Kit and ROS until discovery or a response completes within ten seconds."""
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            await omni.kit.app.get_app().next_update_async()
            spin()
            if condition():
                return
        self.fail(failure_message)

    def create_attributes(self, prim_path: Any) -> Any:
        """Handle create_attributes operation.

        Args:
            prim_path: USD prim path where attributes are created.

        Returns:
            Attribute names and expected values.
        """

        def rand(size: Any, dtype: Any = "float", as_list: Any = False) -> Any:
            # list
            if as_list:
                return [rand(size, dtype, False) for _ in range(np.random.randint(1, 6))]
            # single value
            if dtype in ["int", "uint"]:
                value = np.random.randint(-127 if dtype == "int" else 0, 127, size).tolist()
                return value[0] if size == (1,) else value
            elif dtype in ["half", "float", "double"]:
                value = (np.round(np.random.uniform(-100, 100, size), 2)).tolist()
                return value[0] if size == (1,) else value
            else:
                raise ValueError

        specs = [
            (Sdf.ValueTypeNames.Asset, json.dumps("./abc")),
            (Sdf.ValueTypeNames.AssetArray, json.dumps(["./abc", "./def"])),
            (Sdf.ValueTypeNames.Bool, json.dumps(True)),
            (Sdf.ValueTypeNames.BoolArray, json.dumps([True, False])),
            (Sdf.ValueTypeNames.Color3d, json.dumps(rand((3,), "double"))),
            (Sdf.ValueTypeNames.Color3dArray, json.dumps(rand((3,), "double", True))),
            (Sdf.ValueTypeNames.Color3f, json.dumps(rand((3,), "float"))),
            (Sdf.ValueTypeNames.Color3fArray, json.dumps(rand((3,), "float", True))),
            (Sdf.ValueTypeNames.Color3h, json.dumps(rand((3,), "half"))),
            (Sdf.ValueTypeNames.Color3hArray, json.dumps(rand((3,), "half", True))),
            (Sdf.ValueTypeNames.Color4d, json.dumps(rand((4,), "double"))),
            (Sdf.ValueTypeNames.Color4dArray, json.dumps(rand((4,), "double", True))),
            (Sdf.ValueTypeNames.Color4f, json.dumps(rand((4,), "float"))),
            (Sdf.ValueTypeNames.Color4fArray, json.dumps(rand((4,), "float", True))),
            (Sdf.ValueTypeNames.Color4h, json.dumps(rand((4,), "half"))),
            (Sdf.ValueTypeNames.Color4hArray, json.dumps(rand((4,), "half", True))),
            (Sdf.ValueTypeNames.Double, json.dumps(rand((1,), "double"))),
            (Sdf.ValueTypeNames.Double2, json.dumps(rand((2,), "double"))),
            (Sdf.ValueTypeNames.Double2Array, json.dumps(rand((2,), "double", True))),
            (Sdf.ValueTypeNames.Double3, json.dumps(rand((3,), "double"))),
            (Sdf.ValueTypeNames.Double3Array, json.dumps(rand((3,), "double", True))),
            (Sdf.ValueTypeNames.Double4, json.dumps(rand((4,), "double"))),
            (Sdf.ValueTypeNames.Double4Array, json.dumps(rand((4,), "double", True))),
            (Sdf.ValueTypeNames.DoubleArray, json.dumps(rand((1,), "double", True))),
            (Sdf.ValueTypeNames.Float, json.dumps(rand((1,), "float"))),
            (Sdf.ValueTypeNames.Float2, json.dumps(rand((2,), "float"))),
            (Sdf.ValueTypeNames.Float2Array, json.dumps(rand((2,), "float", True))),
            (Sdf.ValueTypeNames.Float3, json.dumps(rand((3,), "float"))),
            (Sdf.ValueTypeNames.Float3Array, json.dumps(rand((3,), "float", True))),
            (Sdf.ValueTypeNames.Float4, json.dumps(rand((4,), "float"))),
            (Sdf.ValueTypeNames.Float4Array, json.dumps(rand((4,), "float", True))),
            (Sdf.ValueTypeNames.FloatArray, json.dumps(rand((1,), "float", True))),
            (Sdf.ValueTypeNames.Frame4d, json.dumps(rand((4, 4), "double"))),
            (Sdf.ValueTypeNames.Frame4dArray, json.dumps(rand((4, 4), "double", True))),
            (Sdf.ValueTypeNames.Half, json.dumps(rand((1,), "half"))),
            (Sdf.ValueTypeNames.Half2, json.dumps(rand((2,), "half"))),
            (Sdf.ValueTypeNames.Half2Array, json.dumps(rand((2,), "half", True))),
            (Sdf.ValueTypeNames.Half3, json.dumps(rand((3,), "half"))),
            (Sdf.ValueTypeNames.Half3Array, json.dumps(rand((3,), "half", True))),
            (Sdf.ValueTypeNames.Half4, json.dumps(rand((4,), "half"))),
            (Sdf.ValueTypeNames.Half4Array, json.dumps(rand((4,), "half", True))),
            (Sdf.ValueTypeNames.HalfArray, json.dumps(rand((1,), "half", True))),
            (Sdf.ValueTypeNames.Int, json.dumps(rand((1,), "int"))),
            (Sdf.ValueTypeNames.Int2, json.dumps(rand((2,), "int"))),
            (Sdf.ValueTypeNames.Int2Array, json.dumps(rand((2,), "int", True))),
            (Sdf.ValueTypeNames.Int3, json.dumps(rand((3,), "int"))),
            (Sdf.ValueTypeNames.Int3Array, json.dumps(rand((3,), "int", True))),
            (Sdf.ValueTypeNames.Int4, json.dumps(rand((4,), "int"))),
            (Sdf.ValueTypeNames.Int4Array, json.dumps(rand((4,), "int", True))),
            (Sdf.ValueTypeNames.Int64, json.dumps(rand((1,), "int"))),
            (Sdf.ValueTypeNames.Int64Array, json.dumps(rand((1,), "int", True))),
            (Sdf.ValueTypeNames.IntArray, json.dumps(rand((1,), "int", True))),
            (Sdf.ValueTypeNames.Matrix2d, json.dumps(rand((2, 2), "double"))),
            (Sdf.ValueTypeNames.Matrix2dArray, json.dumps(rand((2, 2), "double", True))),
            (Sdf.ValueTypeNames.Matrix3d, json.dumps(rand((3, 3), "double"))),
            (Sdf.ValueTypeNames.Matrix3dArray, json.dumps(rand((3, 3), "double", True))),
            (Sdf.ValueTypeNames.Matrix4d, json.dumps(rand((4, 4), "double"))),
            (Sdf.ValueTypeNames.Matrix4dArray, json.dumps(rand((4, 4), "double", True))),
            (Sdf.ValueTypeNames.Normal3d, json.dumps(rand((3,), "double"))),
            (Sdf.ValueTypeNames.Normal3dArray, json.dumps(rand((3,), "double", True))),
            (Sdf.ValueTypeNames.Normal3f, json.dumps(rand((3,), "float"))),
            (Sdf.ValueTypeNames.Normal3fArray, json.dumps(rand((3,), "float", True))),
            (Sdf.ValueTypeNames.Normal3h, json.dumps(rand((3,), "half"))),
            (Sdf.ValueTypeNames.Normal3hArray, json.dumps(rand((3,), "half", True))),
            (Sdf.ValueTypeNames.Point3d, json.dumps(rand((3,), "double"))),
            (Sdf.ValueTypeNames.Point3dArray, json.dumps(rand((3,), "double", True))),
            (Sdf.ValueTypeNames.Point3f, json.dumps(rand((3,), "float"))),
            (Sdf.ValueTypeNames.Point3fArray, json.dumps(rand((3,), "float", True))),
            (Sdf.ValueTypeNames.Point3h, json.dumps(rand((3,), "half"))),
            (Sdf.ValueTypeNames.Point3hArray, json.dumps(rand((3,), "half", True))),
            (Sdf.ValueTypeNames.Quatd, json.dumps(rand((4,), "double"))),
            (Sdf.ValueTypeNames.QuatdArray, json.dumps(rand((4,), "double", True))),
            (Sdf.ValueTypeNames.Quatf, json.dumps(rand((4,), "float"))),
            (Sdf.ValueTypeNames.QuatfArray, json.dumps(rand((4,), "float", True))),
            (Sdf.ValueTypeNames.Quath, json.dumps(rand((4,), "half"))),
            (Sdf.ValueTypeNames.QuathArray, json.dumps(rand((4,), "half", True))),
            (Sdf.ValueTypeNames.String, json.dumps("abcd")),
            (Sdf.ValueTypeNames.StringArray, json.dumps(["abcd", "efgh"])),
            (Sdf.ValueTypeNames.TexCoord2d, json.dumps(rand((2,), "double"))),
            (Sdf.ValueTypeNames.TexCoord2dArray, json.dumps(rand((2,), "double", True))),
            (Sdf.ValueTypeNames.TexCoord2f, json.dumps(rand((2,), "float"))),
            (Sdf.ValueTypeNames.TexCoord2fArray, json.dumps(rand((2,), "float", True))),
            (Sdf.ValueTypeNames.TexCoord2h, json.dumps(rand((2,), "half"))),
            (Sdf.ValueTypeNames.TexCoord2hArray, json.dumps(rand((2,), "half", True))),
            (Sdf.ValueTypeNames.TexCoord3d, json.dumps(rand((3,), "double"))),
            (Sdf.ValueTypeNames.TexCoord3dArray, json.dumps(rand((3,), "double", True))),
            (Sdf.ValueTypeNames.TexCoord3f, json.dumps(rand((3,), "float"))),
            (Sdf.ValueTypeNames.TexCoord3fArray, json.dumps(rand((3,), "float", True))),
            (Sdf.ValueTypeNames.TexCoord3h, json.dumps(rand((3,), "half"))),
            (Sdf.ValueTypeNames.TexCoord3hArray, json.dumps(rand((3,), "half", True))),
            (Sdf.ValueTypeNames.TimeCode, json.dumps(rand((1,), "double"))),
            (Sdf.ValueTypeNames.TimeCodeArray, json.dumps(rand((1,), "double", True))),
            (Sdf.ValueTypeNames.Token, json.dumps("abcde")),
            (Sdf.ValueTypeNames.TokenArray, json.dumps(["abcde", "fghij"])),
            (Sdf.ValueTypeNames.UChar, json.dumps(rand((1,), "uint"))),
            (Sdf.ValueTypeNames.UCharArray, json.dumps(rand((1,), "uint", True))),
            (Sdf.ValueTypeNames.UInt, json.dumps(rand((1,), "uint"))),
            (Sdf.ValueTypeNames.UInt64, json.dumps(rand((1,), "uint"))),
            (Sdf.ValueTypeNames.UInt64Array, json.dumps(rand((1,), "uint", True))),
            (Sdf.ValueTypeNames.UIntArray, json.dumps(rand((1,), "uint", True))),
            (Sdf.ValueTypeNames.Vector3d, json.dumps(rand((3,), "double"))),
            (Sdf.ValueTypeNames.Vector3dArray, json.dumps(rand((3,), "double", True))),
            (Sdf.ValueTypeNames.Vector3f, json.dumps(rand((3,), "float"))),
            (Sdf.ValueTypeNames.Vector3fArray, json.dumps(rand((3,), "float", True))),
            (Sdf.ValueTypeNames.Vector3h, json.dumps(rand((3,), "half"))),
            (Sdf.ValueTypeNames.Vector3hArray, json.dumps(rand((3,), "half", True))),
        ]

        stage = omni.usd.get_context().get_stage()
        prim = stage.DefinePrim(prim_path)
        attributes = []
        for i, spec in enumerate(specs):
            name = f"attr_{i}"
            prim.CreateAttribute(name, spec[0])
            attributes.append((name, spec[1], spec[0]))
        return attributes

    def check_values(self, a: Any, b: Any) -> None:
        """Handle check_values operation.

        Args:
            a: First serialized value.
            b: Second serialized value.
        """
        a = json.loads(a)
        b = json.loads(b)
        try:
            self.assertTrue(np.allclose(np.array(a), np.array(b), atol=0.1))
        except TypeError:
            self.assertEqual(a, b)

    # ----------------------------------------------------------------------
    async def test_service_get_prims(self) -> None:
        """Test service get prims."""
        try:
            import isaac_ros2_messages.srv
        except ImportError as e:
            print("Skipping test because the ROS2 isaac_ros2_messages package is not available")
            return

        import rclpy

        # define graph
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ServicePrim", "isaacsim.ros2.bridge.ROS2ServicePrim"),
                ],
                og.Controller.Keys.SET_VALUES: [("ServicePrim.inputs:nodeNamespace", self._service_namespace)],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ServicePrim.inputs:execIn"),
                ],
            },
        )

        # node and client
        ros2_node = self.create_node("isaac_sim_test_service")
        client = ros2_node.create_client(isaac_ros2_messages.srv.GetPrims, f"{self._service_namespace}/get_prims")

        def spin() -> None:
            rclpy.spin_once(ros2_node, timeout_sec=0)

        self._timeline.play()
        await self._wait_for_ros_condition(client.service_is_ready, spin, "Timed out discovering prim service")

        request = isaac_ros2_messages.srv.GetPrims.Request()
        request.path = "/ActionGraph"
        future = client.call_async(request)

        await self._wait_for_ros_condition(future.done, spin, "Timed out waiting for GetPrims response")
        result = future.result()

        print("request:", request)
        print("result:", result)

        self.assertIsNotNone(result)
        self.assertTrue(result.success)
        self.assertEqual(result.message, "")
        self.assertIn("/ActionGraph", result.paths)
        self.assertIn("/ActionGraph/OnPlaybackTick", result.paths)
        self.assertIn("/ActionGraph/ServicePrim", result.paths)

    # ----------------------------------------------------------------------
    async def test_service_get_prim_attributes(self) -> None:
        """Test service get prim attributes."""
        try:
            import isaac_ros2_messages.srv
        except ImportError as e:
            print("Skipping test because the ROS2 isaac_ros2_messages package is not available")
            return

        import rclpy

        # define graph
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ServicePrim", "isaacsim.ros2.bridge.ROS2ServicePrim"),
                ],
                og.Controller.Keys.SET_VALUES: [("ServicePrim.inputs:nodeNamespace", self._service_namespace)],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ServicePrim.inputs:execIn"),
                ],
            },
        )

        # node and client
        ros2_node = self.create_node("isaac_sim_test_service")
        client = ros2_node.create_client(
            isaac_ros2_messages.srv.GetPrimAttributes, f"{self._service_namespace}/get_prim_attributes"
        )

        def spin() -> None:
            rclpy.spin_once(ros2_node, timeout_sec=0)

        self._timeline.play()
        await self._wait_for_ros_condition(client.service_is_ready, spin, "Timed out discovering prim service")

        request = isaac_ros2_messages.srv.GetPrimAttributes.Request()
        request.path = "/ActionGraph"
        future = client.call_async(request)

        await self._wait_for_ros_condition(future.done, spin, "Timed out waiting for GetPrimAttributes response")
        result = future.result()

        print("request:", request)
        print("result:", result)

        self.assertIsNotNone(result)
        self.assertTrue(result.success)
        self.assertEqual(result.message, "")
        self.assertIn("evaluationMode", result.names)
        self.assertIn("token", result.types)

    # ----------------------------------------------------------------------
    async def test_service_get_set_prim_attribute(self) -> None:
        """Test service get set prim attribute."""
        try:
            import isaac_ros2_messages.srv
        except ImportError as e:
            print("Skipping test because the ROS2 isaac_ros2_messages package is not available")
            return

        import rclpy

        # define graph
        test_graph, new_nodes, _, _ = og.Controller.edit(
            {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ServicePrim", "isaacsim.ros2.bridge.ROS2ServicePrim"),
                ],
                og.Controller.Keys.SET_VALUES: [("ServicePrim.inputs:nodeNamespace", self._service_namespace)],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ServicePrim.inputs:execIn"),
                ],
            },
        )

        # create attributes for testing
        prim_path = "/Prim"
        specs = self.create_attributes(prim_path)

        # node and client
        ros2_node = self.create_node("isaac_sim_test_service")
        client_get = ros2_node.create_client(
            isaac_ros2_messages.srv.GetPrimAttribute, f"{self._service_namespace}/get_prim_attribute"
        )
        client_set = ros2_node.create_client(
            isaac_ros2_messages.srv.SetPrimAttribute, f"{self._service_namespace}/set_prim_attribute"
        )

        def spin() -> None:
            rclpy.spin_once(ros2_node, timeout_sec=0)

        self._timeline.play()
        await self._wait_for_ros_condition(
            lambda: client_get.service_is_ready() and client_set.service_is_ready(),
            spin,
            "Timed out discovering prim attribute services",
        )

        for spec in specs:
            print("---")

            # set the attribute
            request_set = isaac_ros2_messages.srv.SetPrimAttribute.Request()
            request_set.path = prim_path
            request_set.attribute = spec[0]
            request_set.value = spec[1]

            future = client_set.call_async(request_set)

            await self._wait_for_ros_condition(
                future.done, spin, f"Timed out waiting for SetPrimAttribute response for {spec[0]}"
            )
            result_set = future.result()

            print("(set) request:", request_set)
            print("(set) result:", result_set)

            self.assertIsNotNone(result_set)
            self.assertTrue(result_set.success)
            self.assertEqual(result_set.message, "")

            # get the attribute
            request_get = isaac_ros2_messages.srv.GetPrimAttribute.Request()
            request_get.path = prim_path
            request_get.attribute = spec[0]

            future = client_get.call_async(request_get)

            await self._wait_for_ros_condition(
                future.done, spin, f"Timed out waiting for GetPrimAttribute response for {spec[0]}"
            )
            result_get = future.result()

            print("(get) request:", request_get)
            print("(get) result:", result_get)

            self.assertIsNotNone(result_get)
            self.assertTrue(result_get.success)
            self.assertEqual(result_get.message, "")
            json.loads(result_get.value)

            self.check_values(spec[1], result_get.value)

        def find_attribute(type_name: Any) -> tuple[str, str]:
            for attr_name, expected_value, attr_type_name in specs:
                if attr_type_name == type_name:
                    return attr_name, expected_value
            raise AssertionError(f"Missing test attribute for {type_name}")

        invalid_matrix_specs = [
            (Sdf.ValueTypeNames.Matrix2d, "5"),
            (Sdf.ValueTypeNames.Matrix3d, "5"),
            (Sdf.ValueTypeNames.Matrix4d, "5"),
            (Sdf.ValueTypeNames.Matrix4d, "[]"),
            (Sdf.ValueTypeNames.Matrix4d, "{}"),
        ]

        for type_name, invalid_value in invalid_matrix_specs:
            attr_name, expected_value = find_attribute(type_name)

            request_set = isaac_ros2_messages.srv.SetPrimAttribute.Request()
            request_set.path = prim_path
            request_set.attribute = attr_name
            request_set.value = invalid_value

            future = client_set.call_async(request_set)

            await self._wait_for_ros_condition(
                future.done, spin, f"Timed out waiting for SetPrimAttribute response for {attr_name}"
            )
            result_set = future.result()

            print("(set invalid matrix) request:", request_set)
            print("(set invalid matrix) result:", result_set)

            self.assertIsNotNone(result_set)
            self.assertFalse(result_set.success)
            self.assertEqual(result_set.message, "Unable to deserialize the attribute")

            request_get = isaac_ros2_messages.srv.GetPrimAttribute.Request()
            request_get.path = prim_path
            request_get.attribute = attr_name

            future = client_get.call_async(request_get)

            await self._wait_for_ros_condition(
                future.done, spin, f"Timed out waiting for GetPrimAttribute response for {attr_name}"
            )
            result_get = future.result()

            print("(get after invalid matrix) request:", request_get)
            print("(get after invalid matrix) result:", result_get)

            self.assertIsNotNone(result_get)
            self.assertTrue(result_get.success)
            self.assertEqual(result_get.message, "")

            self.check_values(expected_value, result_get.value)
