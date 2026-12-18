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


"""Verify ROS 2 pose tree publishing.

Covers duplicate-name handling, frame-name overrides, and
compute-transform-tree graph integration.
"""

from collections.abc import Callable

import carb.logging
import numpy as np
import omni.graph.core as og
import omni.kit.commands
import omni.kit.test
import omni.kit.usd
import usdrt.Sdf
from isaacsim.core.experimental.prims import XformPrim
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.core.nodes.scripts.utils import set_target_prims
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase
from pxr import Gf, Sdf, UsdGeom
from usd.schema.isaac import robot_schema

from .common import add_cube, add_franka, get_qos_profile


class TestRos2PoseTree(ROS2TestCase):
    """Verify TFMessage output from ROS 2 pose tree publishing graphs."""

    async def setUp(self) -> None:
        """Create a fresh stage for pose tree publishing tests."""
        await super().setUp()
        await omni.usd.get_context().new_stage_async()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Run shared ROS 2 cleanup after pose tree tests."""
        await super().tearDown()

    def _enable_tf_aggregation(self) -> None:
        """Ensure these tests exercise the aggregated TF publisher path."""
        import carb.settings

        carb.settings.get_settings().set_bool("/exts/isaacsim.ros2.nodes/tfAggregation/enabled", True)

    def _find_tf_message_with_children(self, messages: list, child_frames: set[str]) -> object | None:
        """Return the newest TF message containing all requested child frames."""
        for message in reversed(messages):
            transforms_by_child = {transform.child_frame_id: transform for transform in message.transforms}
            if child_frames.issubset(transforms_by_child):
                return message
        return None

    def _assert_same_tf_timestamp(self, message: object) -> None:
        """Check an aggregated TF message stamps all transforms with one time."""
        stamps = {(transform.header.stamp.sec, transform.header.stamp.nanosec) for transform in message.transforms}
        self.assertEqual(len(stamps), 1)

    def _assert_transform(self, transform: object, parent_frame: str, translation: tuple[float, float, float]) -> None:
        """Check the stable fields we expect from the test graph inputs."""
        self.assertEqual(transform.header.frame_id, parent_frame)
        self.assertAlmostEqual(transform.transform.translation.x, translation[0])
        self.assertAlmostEqual(transform.transform.translation.y, translation[1])
        self.assertAlmostEqual(transform.transform.translation.z, translation[2])
        self.assertAlmostEqual(transform.transform.rotation.x, 0.0)
        self.assertAlmostEqual(transform.transform.rotation.y, 0.0)
        self.assertAlmostEqual(transform.transform.rotation.z, 0.0)
        self.assertAlmostEqual(transform.transform.rotation.w, 1.0)

    async def _wait_for_aggregated_tf_message(
        self,
        node: object,
        topic_name: str,
        messages: list,
        child_frames: set[str],
        max_frames: int = 120,
        per_frame_callback: Callable[[], None] | None = None,
    ) -> object:
        """Play the graph until one aggregated TF message reaches the ROS subscriber."""
        import rclpy

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)
            if per_frame_callback is not None:
                per_frame_callback()

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        self.assertEqual(node.count_publishers(topic_name), 1)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(messages, child_frames) is not None,
            max_frames=max_frames,
            per_frame_callback=spin,
            failure_message=f"Expected aggregated TF message on {topic_name} containing {sorted(child_frames)}",
        )

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()
        message = self._find_tf_message_with_children(messages, child_frames)
        self.assertIsNotNone(message)
        return message

    async def test_pose_tree(self) -> None:
        """Test pose tree."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        await add_franka(self._assets_root_path)
        await add_cube("/cube", 0.75, (2.00, 0, 0.75))

        self._tf_data = None
        self._tf_data_prev = None

        def tf_callback(data: TFMessage) -> None:
            self._tf_data = data

        node = self.create_node("tf_tester")
        tf_sub = self.create_subscription(node, TFMessage, "/tf_test", tf_callback, get_qos_profile())

        try:
            og.Controller.edit(
                {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
                {
                    og.Controller.Keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ],
                    og.Controller.Keys.SET_VALUES: [
                        ("PublishTF.inputs:topicName", "/tf_test"),
                        (
                            "PublishTF.inputs:targetPrims",
                            [
                                usdrt.Sdf.Path("/panda"),
                                usdrt.Sdf.Path("/cube"),
                                usdrt.Sdf.Path("/panda/panda_hand/geometry"),
                                usdrt.Sdf.Path("/panda/panda_hand"),
                            ],
                        ),
                    ],
                    og.Controller.Keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                        ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ],
                },
            )
        except Exception as e:
            print(e)

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, "/tf_test", timeout_sec=10.0, per_frame_callback=spin)
        await self.simulate_until_condition(
            lambda: self._tf_data is not None and len(self._tf_data.transforms) == 14,
            max_frames=240,
            per_frame_callback=spin,
            failure_message="Timed out waiting for the complete 14-transform pose tree",
        )

        # checks
        self.assertEqual(len(self._tf_data.transforms), 14)  # there are 12 items in the tree.
        self.assertEqual(self._tf_data.transforms[12].header.frame_id, "world")  # check cube's parent is world

        # the pose of panda_hand (a rigid body) should match the pose of the geometry xform (non rigid body) child.
        self.assertEqual(
            self._tf_data.transforms[12].transform.translation, self._tf_data.transforms[13].transform.translation
        )
        # print(self._tf_data.transforms)

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()
        self._tf_data_prev = self._tf_data
        self._tf_data = None

        # add a parent prim
        set_target_prims(
            primPath="/ActionGraph/PublishTF", inputName="inputs:parentPrim", targetPrimPaths=["/panda/panda_link0"]
        )

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, "/tf_test", timeout_sec=10.0, per_frame_callback=spin)

        def received_reparented_tree() -> bool:
            if self._tf_data is None:
                return False
            return any(
                transform.header.frame_id == "panda_link0" and transform.child_frame_id == "panda_link1"
                for transform in self._tf_data.transforms
            )

        await self.simulate_until_condition(received_reparented_tree, max_frames=120, per_frame_callback=spin)

        # checks
        reparented_transform = next(
            transform for transform in self._tf_data.transforms if transform.child_frame_id == "panda_link1"
        )
        self.assertEqual(reparented_transform.header.frame_id, "panda_link0")

        self._timeline.stop()
        spin()

    async def test_duplicate_names_tree(self) -> None:
        """Test duplicate names tree."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        await add_franka(self._assets_root_path)

        await add_cube("/cube0/cube", 0.75, (2.00, 0, 0.75))
        await add_cube("/cube1/cube", 0.75, (3.00, 0, 0.75))
        await add_cube("/cube2/cube", 0.75, (4.00, 0, 0.75))

        stage = omni.usd.get_context().get_stage()

        cube2 = stage.GetPrimAtPath("/cube2/cube")

        cube2.CreateAttribute(robot_schema.Attributes.NAME_OVERRIDE.name, Sdf.ValueTypeNames.String, True).Set(
            "Cube_override"
        )

        self._tf_data = None
        self._tf_data_prev = None

        def tf_callback(data: TFMessage) -> None:
            self._tf_data = data

        node = self.create_node("tf_tester")
        tf_sub = self.create_subscription(node, TFMessage, "/tf_test", tf_callback, 10)

        try:
            og.Controller.edit(
                {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
                {
                    og.Controller.Keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ],
                    og.Controller.Keys.SET_VALUES: [
                        ("PublishTF.inputs:topicName", "/tf_test"),
                        (
                            "PublishTF.inputs:targetPrims",
                            [
                                usdrt.Sdf.Path("/panda"),
                                usdrt.Sdf.Path("/cube0/cube"),
                                usdrt.Sdf.Path("/cube1/cube"),
                                usdrt.Sdf.Path("/cube2/cube"),
                            ],
                        ),
                        (
                            "PublishTF.inputs:parentPrim",
                            [usdrt.Sdf.Path("/panda")],
                        ),
                    ],
                    og.Controller.Keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                        ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ],
                },
            )
        except Exception as e:
            print(e)

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, "/tf_test", timeout_sec=10.0, per_frame_callback=spin)
        await self.simulate_until_condition(lambda: self._tf_data is not None, max_frames=120, per_frame_callback=spin)

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()
        self._tf_data_prev = self._tf_data
        self._tf_data = None

        # add a parent prim
        set_target_prims(
            primPath="/ActionGraph/PublishTF", inputName="inputs:parentPrim", targetPrimPaths=["/cube0/cube"]
        )

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()

        def received_reparented_duplicate_tree() -> bool:
            if self._tf_data is None:
                return False
            tf_by_child = {t.child_frame_id: t for t in self._tf_data.transforms}
            return all(
                child_frame in tf_by_child and tf_by_child[child_frame].header.frame_id == "cube"
                for child_frame in ("cube1_cube", "Cube_override")
            )

        await self.simulate_until_condition(
            received_reparented_duplicate_tree,
            max_frames=120,
            per_frame_callback=spin,
        )

        # checks
        tf_by_child = {t.child_frame_id: t for t in self._tf_data.transforms}
        self.assertEqual(tf_by_child["cube1_cube"].header.frame_id, "cube")
        self.assertEqual(tf_by_child["Cube_override"].header.frame_id, "cube")

        self._timeline.stop()
        spin()

    async def test_frame_name_override(self) -> None:
        """Test frame name override."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        # Create two Franka robots at different paths

        asset_path = self._assets_root_path + "/Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
        stage_utils.add_reference_to_stage(usd_path=asset_path, path="/World/panda1")
        stage_utils.add_reference_to_stage(usd_path=asset_path, path="/World/panda2")

        stage = omni.usd.get_context().get_stage()

        # Verify robots were created
        panda1 = stage.GetPrimAtPath("/World/panda1")
        panda2 = stage.GetPrimAtPath("/World/panda2")

        self.assertTrue(panda1.IsValid(), "First robot not created successfully")
        self.assertTrue(panda2.IsValid(), "Second robot not created successfully")

        # Set position of second robot
        XformPrim(
            "/World/panda2",
            reset_xform_op_properties=True,
            positions=np.array([[1.5, 0.0, 0.0]]),
        )

        stage = omni.usd.get_context().get_stage()
        self._tf_data = None

        def tf_callback(data: TFMessage) -> None:
            self._tf_data = data

        node = self.create_node("tf_tester")
        self._tf_sub = self.create_subscription(node, TFMessage, "/tf_test", tf_callback, 10)

        try:
            og.Controller.edit(
                {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
                {
                    og.Controller.Keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ],
                    og.Controller.Keys.SET_VALUES: [
                        ("PublishTF.inputs:topicName", "/tf_test"),
                        (
                            "PublishTF.inputs:targetPrims",
                            [
                                usdrt.Sdf.Path("/World/panda1"),
                                usdrt.Sdf.Path("/World/panda2"),
                            ],
                        ),
                    ],
                    og.Controller.Keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                        ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ],
                },
            )
        except Exception as e:
            print(e)

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        franka_links = ["panda_link0", "panda_link1", "panda_link2", "panda_hand"]

        def received_uniquely_named_frames() -> bool:
            if self._tf_data is None:
                return False
            frame_ids = {transform.child_frame_id for transform in self._tf_data.transforms}
            return all(link in frame_ids and f"World_panda2_{link}" in frame_ids for link in franka_links)

        # Run the simulation which will trigger the CARB_LOG_WARN when processing the duplicate "base_link" names
        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.simulate_until_condition(
            received_uniquely_named_frames,
            max_frames=240,
            per_frame_callback=spin,
            failure_message="Timed out waiting for original and uniquely renamed transform frames",
        )

        self._timeline.stop()
        spin()

        # Verify transforms were published with unique names
        self.assertIsNotNone(self._tf_data)

        # Creating dict to store all frame IDs from both robots
        original_frames = set()
        renamed_frames = set()

        # Collect frame IDs from TF message
        frame_ids = []
        for transform in self._tf_data.transforms:
            frame_ids.append(transform.child_frame_id)

        # Check for original and renamed frames
        for link in franka_links:
            if link in frame_ids:
                original_frames.add(link)

            renamed_pattern = "World_panda2_" + link
            for frame_id in frame_ids:
                if renamed_pattern in frame_id:
                    renamed_frames.add(frame_id)

        # Verify we found original frames
        self.assertTrue(len(original_frames) > 0, f"No original frames found. All frames: {frame_ids}")

        # Verify we found renamed frames
        self.assertTrue(len(renamed_frames) > 0, f"No renamed frames found. All frames: {frame_ids}")

        # Verify for each original frame, there's a corresponding renamed frame
        for link in franka_links:
            if link in original_frames:
                renamed_exists = False
                expected_renamed = "World_panda2_" + link
                for renamed in renamed_frames:
                    if expected_renamed in renamed:
                        renamed_exists = True
                        break

                self.assertTrue(renamed_exists, f"Original frame {link} should have a renamed frames")

    async def test_tf_aggregation_raw(self) -> None:
        """Two raw TF nodes share one ROS publisher and emit one combined TFMessage."""
        from tf2_msgs.msg import TFMessage

        self._enable_tf_aggregation()

        topic_name = "/tf_aggregation_raw_test"
        expected_children = {"tf_aggregation_base", "tf_aggregation_camera"}
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_aggregation_raw_tester")
        tf_sub = self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        og.Controller.edit(
            {"graph_path": "/TfAggregationRawGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("RawBase", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                    ("RawCamera", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("RawBase.inputs:topicName", topic_name),
                    ("RawBase.inputs:parentFrameId", "world"),
                    ("RawBase.inputs:childFrameId", "tf_aggregation_base"),
                    ("RawBase.inputs:translation", Gf.Vec3d(1.0, 2.0, 0.25)),
                    ("RawCamera.inputs:topicName", topic_name),
                    ("RawCamera.inputs:parentFrameId", "tf_aggregation_base"),
                    ("RawCamera.inputs:childFrameId", "tf_aggregation_camera"),
                    ("RawCamera.inputs:translation", Gf.Vec3d(0.5, -1.0, 1.5)),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "RawBase.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "RawCamera.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "RawBase.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "RawCamera.inputs:timeStamp"),
                ],
            },
        )

        message = await self._wait_for_aggregated_tf_message(node, topic_name, tf_messages, expected_children)
        self.assertEqual(len(message.transforms), 2)
        self._assert_same_tf_timestamp(message)

        transforms_by_child = {transform.child_frame_id: transform for transform in message.transforms}
        self.assertEqual(set(transforms_by_child), expected_children)
        self._assert_transform(transforms_by_child["tf_aggregation_base"], "world", (1.0, 2.0, 0.25))
        self._assert_transform(transforms_by_child["tf_aggregation_camera"], "tf_aggregation_base", (0.5, -1.0, 1.5))

    async def test_tf_aggregation_mixed(self) -> None:
        """Raw and transform-tree TF nodes aggregate into one combined TFMessage."""
        from tf2_msgs.msg import TFMessage

        self._enable_tf_aggregation()

        topic_name = "/tf_aggregation_mixed_test"
        expected_children = {"tf_aggregation_raw_child", "tf_aggregation_tree_child"}
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_aggregation_mixed_tester")
        tf_sub = self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        og.Controller.edit(
            {"graph_path": "/TfAggregationMixedGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("RawTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                    ("TreeTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("RawTF.inputs:topicName", topic_name),
                    ("RawTF.inputs:parentFrameId", "world"),
                    ("RawTF.inputs:childFrameId", "tf_aggregation_raw_child"),
                    ("RawTF.inputs:translation", Gf.Vec3d(2.0, 0.0, 0.0)),
                    ("TreeTF.inputs:topicName", topic_name),
                    ("TreeTF.inputs:parentFrames", ["world"]),
                    ("TreeTF.inputs:childFrames", ["tf_aggregation_tree_child"]),
                    ("TreeTF.inputs:translations", [Gf.Vec3d(0.0, 3.0, 0.5)]),
                    ("TreeTF.inputs:orientations", [Gf.Vec4d(0.0, 0.0, 0.0, 1.0)]),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "RawTF.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "TreeTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "RawTF.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "TreeTF.inputs:timeStamp"),
                ],
            },
        )

        message = await self._wait_for_aggregated_tf_message(node, topic_name, tf_messages, expected_children)
        self.assertEqual(len(message.transforms), 2)
        self._assert_same_tf_timestamp(message)

        transforms_by_child = {transform.child_frame_id: transform for transform in message.transforms}
        self.assertEqual(set(transforms_by_child), expected_children)
        self._assert_transform(transforms_by_child["tf_aggregation_raw_child"], "world", (2.0, 0.0, 0.0))
        self._assert_transform(transforms_by_child["tf_aggregation_tree_child"], "world", (0.0, 3.0, 0.5))

    async def test_tf_aggregation_computed_and_manual_stage_units(self) -> None:
        """Aggregate Computed and Manual transforms while preserving each mode's translation units."""
        from tf2_msgs.msg import TFMessage

        self._set_tf_aggregation(True)
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 0.01)

        topic_name = "/tf_aggregation_computed_manual_units_test"
        expected_children = {"manual_child", "computed_child"}
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_aggregation_computed_manual_units_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        og.Controller.edit(
            {"graph_path": "/TfAggregationComputedManualGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ManualTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ("ComputedTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("ManualTF.inputs:topicName", topic_name),
                    ("ManualTF.inputs:mode", "Manual"),
                    ("ManualTF.inputs:manualParentFrameId", "world"),
                    ("ManualTF.inputs:manualChildFrameId", "manual_child"),
                    ("ManualTF.inputs:manualTranslation", Gf.Vec3d(2.0, 0.0, 0.0)),
                    ("ComputedTF.inputs:topicName", topic_name),
                    ("ComputedTF.inputs:parentFrames", ["manual_child"]),
                    ("ComputedTF.inputs:childFrames", ["computed_child"]),
                    ("ComputedTF.inputs:translations", [Gf.Vec3d(0.0, 300.0, 50.0)]),
                    ("ComputedTF.inputs:orientations", [Gf.Vec4d(0.0, 0.0, 0.0, 1.0)]),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ManualTF.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "ComputedTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "ManualTF.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "ComputedTF.inputs:timeStamp"),
                ],
            },
        )

        message = await self._wait_for_aggregated_tf_message(node, topic_name, tf_messages, expected_children)
        self.assertEqual(len(message.transforms), 2)
        self._assert_same_tf_timestamp(message)

        transforms_by_child = {transform.child_frame_id: transform for transform in message.transforms}
        self.assertEqual(set(transforms_by_child), expected_children)
        self._assert_transform(transforms_by_child["manual_child"], "world", (2.0, 0.0, 0.0))
        self._assert_transform(transforms_by_child["computed_child"], "manual_child", (0.0, 3.0, 0.5))

    async def test_tf_aggregation_static(self) -> None:
        """Static raw TF nodes share one transient-local publisher and do not republish unchanged transforms."""
        import rclpy
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
        from tf2_msgs.msg import TFMessage

        self._enable_tf_aggregation()

        topic_name = "/tf_static_aggregation_test"
        expected_children = {"tf_aggregation_static_base", "tf_aggregation_static_sensor"}
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_aggregation_static_tester")
        tf_static_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        tf_static_sub = self.create_subscription(node, TFMessage, topic_name, tf_callback, tf_static_qos)

        og.Controller.edit(
            {"graph_path": "/TfAggregationStaticGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("StaticBase", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                    ("StaticSensor", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("StaticBase.inputs:topicName", topic_name),
                    ("StaticBase.inputs:staticPublisher", True),
                    ("StaticBase.inputs:parentFrameId", "world"),
                    ("StaticBase.inputs:childFrameId", "tf_aggregation_static_base"),
                    ("StaticBase.inputs:translation", Gf.Vec3d(0.25, 0.0, 0.0)),
                    ("StaticSensor.inputs:topicName", topic_name),
                    ("StaticSensor.inputs:staticPublisher", True),
                    ("StaticSensor.inputs:parentFrameId", "tf_aggregation_static_base"),
                    ("StaticSensor.inputs:childFrameId", "tf_aggregation_static_sensor"),
                    ("StaticSensor.inputs:translation", Gf.Vec3d(0.0, 0.0, 1.25)),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "StaticBase.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "StaticSensor.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "StaticBase.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "StaticSensor.inputs:timeStamp"),
                ],
            },
        )

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        self.assertEqual(node.count_publishers(topic_name), 1)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, expected_children) is not None,
            max_frames=120,
            per_frame_callback=spin,
            failure_message=f"Expected aggregated static TF message on {topic_name}",
        )

        message = self._find_tf_message_with_children(tf_messages, expected_children)
        self.assertIsNotNone(message)
        self.assertEqual(len(message.transforms), 2)
        self._assert_same_tf_timestamp(message)

        transforms_by_child = {transform.child_frame_id: transform for transform in message.transforms}
        self.assertEqual(set(transforms_by_child), expected_children)
        self._assert_transform(transforms_by_child["tf_aggregation_static_base"], "world", (0.25, 0.0, 0.0))
        self._assert_transform(
            transforms_by_child["tf_aggregation_static_sensor"], "tf_aggregation_static_base", (0.0, 0.0, 1.25)
        )

        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
            spin()
        delivered_count = len(tf_messages)
        for _ in range(20):
            await omni.kit.app.get_app().next_update_async()
            spin()
        self.assertEqual(len(tf_messages), delivered_count)

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()

    async def test_compute_transform_tree_pipeline(self) -> None:
        """Test OgnIsaacComputeTransformTree -> OgnROS2PublishTransformTree external data path."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        await add_franka(self._assets_root_path)

        self._tf_data = None

        def tf_callback(data: TFMessage) -> None:
            self._tf_data = data

        node = self.create_node("tf_pipeline_tester")
        tf_sub = self.create_subscription(node, TFMessage, "/tf_pipeline_test", tf_callback, get_qos_profile())

        try:
            og.Controller.edit(
                {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
                {
                    og.Controller.Keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("ComputeTF", "isaacsim.core.nodes.IsaacComputeTransformTree"),
                        ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ],
                    og.Controller.Keys.SET_VALUES: [
                        ("PublishTF.inputs:topicName", "/tf_pipeline_test"),
                        ("ComputeTF.inputs:targetPrims", [usdrt.Sdf.Path("/panda")]),
                    ],
                    og.Controller.Keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "ComputeTF.inputs:execIn"),
                        ("ComputeTF.outputs:execOut", "PublishTF.inputs:execIn"),
                        ("ComputeTF.outputs:parentFrames", "PublishTF.inputs:parentFrames"),
                        ("ComputeTF.outputs:childFrames", "PublishTF.inputs:childFrames"),
                        ("ComputeTF.outputs:translations", "PublishTF.inputs:translations"),
                        ("ComputeTF.outputs:orientations", "PublishTF.inputs:orientations"),
                        ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ],
                },
            )
        except Exception as e:
            print(e)

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.simulate_until_condition(lambda: self._tf_data is not None, max_frames=60, per_frame_callback=spin)

        self.assertIsNotNone(self._tf_data, "Expected TF data to be published via compute pipeline")
        self.assertGreater(len(self._tf_data.transforms), 0, "Expected at least one transform")

        # Without a parentPrim on ComputeTF, root link parent frame should be "world"
        root_transforms = [t for t in self._tf_data.transforms if t.header.frame_id == "world"]
        self.assertGreater(len(root_transforms), 0, "Expected at least one transform with 'world' as parent frame")

        # Franka has 11 rigid body links detected via UsdPhysicsRigidBodyAPI traversal
        self.assertEqual(len(self._tf_data.transforms), 11, "Expected 11 transforms for Franka articulation")

        self._timeline.stop()
        spin()

    def _make_compute_message_collector(
        self, node_path: str, severities: tuple[int, ...]
    ) -> tuple[Callable[[], None], list[str]]:
        """Return a per-frame callback that accumulates a node's compute messages.

        OmniGraph keeps only the messages from a node's most recent evaluation, so a message logged once
        during setup must be sampled every frame to be observed.
        """
        collected: list[str] = []

        def collect() -> None:
            og_node = og.Controller.node(node_path)
            for severity in severities:
                for message in og_node.get_compute_messages(severity):
                    if message not in collected:
                        collected.append(message)

        return collect, collected

    async def test_manual_mode_only(self) -> None:
        """Manual mode publishes exactly the manual transform, unscaled in meters, with no warnings or errors."""
        from tf2_msgs.msg import TFMessage

        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)

        topic_name = "/tf_manual_mode_test"
        rotation_xyzw = (0.1, 0.2, 0.3, float(np.sqrt(1.0 - 0.14)))
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        og.Controller.edit(
            {"graph_path": "/ManualModeGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("PublishTF.inputs:topicName", topic_name),
                    ("PublishTF.inputs:mode", "Manual"),
                    ("PublishTF.inputs:manualParentFrameId", "odom"),
                    ("PublishTF.inputs:manualChildFrameId", "manual_base_link"),
                    ("PublishTF.inputs:manualTranslation", Gf.Vec3d(1.5, -2.0, 0.25)),
                    ("PublishTF.inputs:manualRotation", list(rotation_xyzw)),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                ],
            },
        )

        collect_messages, node_messages = self._make_compute_message_collector(
            "/ManualModeGraph/PublishTF", (og.WARNING, og.ERROR)
        )
        message = await self._wait_for_aggregated_tf_message(
            node, topic_name, tf_messages, {"manual_base_link"}, per_frame_callback=collect_messages
        )

        self.assertEqual(len(message.transforms), 1)
        transform = message.transforms[0]
        self.assertEqual(transform.header.frame_id, "odom")
        self.assertEqual(transform.child_frame_id, "manual_base_link")
        # Translation is in meters and must not be scaled by the stage's `metersPerUnit`.
        self.assertAlmostEqual(transform.transform.translation.x, 1.5)
        self.assertAlmostEqual(transform.transform.translation.y, -2.0)
        self.assertAlmostEqual(transform.transform.translation.z, 0.25)
        self.assertAlmostEqual(transform.transform.rotation.x, rotation_xyzw[0])
        self.assertAlmostEqual(transform.transform.rotation.y, rotation_xyzw[1])
        self.assertAlmostEqual(transform.transform.rotation.z, rotation_xyzw[2])
        self.assertAlmostEqual(transform.transform.rotation.w, rotation_xyzw[3])

        # Per-node compute messages are recorded on every occurrence, unlike the process-wide warn-once `targetPrims`
        # deprecation log, so this also covers the "no valid target prim" and simulation-view errors.
        self.assertEqual(node_messages, [], f"Unexpected compute warnings/errors: {node_messages}")

    async def test_manual_mode_follows_connected_input(self) -> None:
        """A connected `manualTranslation` moves the manual transform every tick."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_manual_mode_moving_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_moving_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        # `MakeVector3` turns the simulation time into a translation that changes on every tick, standing in for
        # an upstream node such as `IsaacComputeOdometry` driving the manually defined frame.
        og.Controller.edit(
            {"graph_path": "/ManualModeMovingGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("MakeTranslation", "omni.graph.nodes.MakeVector3"),
                    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("PublishTF.inputs:topicName", topic_name),
                    ("PublishTF.inputs:mode", "Manual"),
                    ("PublishTF.inputs:manualParentFrameId", "odom"),
                    ("PublishTF.inputs:manualChildFrameId", "moving_child"),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ("ReadSimTime.outputs:simulationTime", "MakeTranslation.inputs:x"),
                    ("MakeTranslation.outputs:tuple", "PublishTF.inputs:manualTranslation"),
                ],
            },
        )

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        def moving_messages() -> list:
            return [m for m in tf_messages if {t.child_frame_id for t in m.transforms} == {"moving_child"}]

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        await self.simulate_until_condition(
            lambda: len(moving_messages()) >= 5,
            max_frames=240,
            per_frame_callback=spin,
            failure_message=f"Expected several TF messages on {topic_name} for moving_child",
        )
        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()

        x_values = [m.transforms[0].transform.translation.x for m in moving_messages()]
        self.assertGreater(x_values[-1], x_values[0], "Manual transform did not follow its connected input")
        self.assertEqual(x_values, sorted(x_values), "Manual transform went backwards while its input advanced")

    async def test_manual_mode_static(self) -> None:
        """A static manual transform is delivered on a transient-local topic and is not republished."""
        import rclpy
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_static_manual_mode_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_static_tester")
        tf_static_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(node, TFMessage, topic_name, tf_callback, tf_static_qos)

        self._create_publish_tf_graph(
            "/ManualModeStaticGraph",
            [
                ("topicName", topic_name),
                ("staticPublisher", True),
                ("mode", "Manual"),
                ("manualParentFrameId", "base_link"),
                ("manualChildFrameId", "manual_static_sensor"),
                ("manualTranslation", Gf.Vec3d(0.0, 0.1, 0.75)),
            ],
        )

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        self.assertEqual(node.count_publishers(topic_name), 1)
        publisher_qos = node.get_publishers_info_by_topic(topic_name)[0].qos_profile
        self.assertEqual(publisher_qos.durability, QoSDurabilityPolicy.TRANSIENT_LOCAL)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, {"manual_static_sensor"}) is not None,
            max_frames=120,
            per_frame_callback=spin,
            failure_message=f"Expected static manual TF message on {topic_name}",
        )

        message = self._find_tf_message_with_children(tf_messages, {"manual_static_sensor"})
        self.assertEqual(len(message.transforms), 1)
        self._assert_transform(message.transforms[0], "base_link", (0.0, 0.1, 0.75))

        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
            spin()
        delivered_count = len(tf_messages)
        for _ in range(20):
            await omni.kit.app.get_app().next_update_async()
            spin()
        self.assertEqual(len(tf_messages), delivered_count)

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()

    async def test_raw_transform_tree_deprecation_warning(self) -> None:
        """The deprecated raw TF node still publishes and reports a deprecation warning on the node."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_raw_deprecation_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_raw_deprecation_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        og.Controller.edit(
            {"graph_path": "/RawDeprecationGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("RawTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("RawTF.inputs:topicName", topic_name),
                    ("RawTF.inputs:parentFrameId", "world"),
                    ("RawTF.inputs:childFrameId", "raw_deprecated_child"),
                    ("RawTF.inputs:translation", Gf.Vec3d(1.0, 0.0, 0.0)),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "RawTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "RawTF.inputs:timeStamp"),
                ],
            },
        )

        node_path = "/RawDeprecationGraph/RawTF"
        compute_occurrences = []
        console_occurrences = []

        def spin_and_collect() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)
            # OmniGraph clears compute messages on the node's next evaluation and the graph evaluates once per update,
            # so a message seen in one sample was logged during that update.
            for warning in og.Controller.node(node_path).get_compute_messages(og.WARNING):
                if "deprecated" in warning:
                    compute_occurrences.append(warning)

        def capture_log(source: str, level: int, filename: str, line_number: int, message: str) -> None:
            # Skip the console echo of the compute message; count only the node's own console warning.
            if source != "omni.graph.core.plugin" and node_path in message and "deprecated" in message:
                console_occurrences.append(message)

        logging = carb.logging.acquire_logging()
        handle = logging.add_logger(capture_log)
        try:
            # Two play cycles: the warning is logged on the first compute of the instance and survives `reset()` on
            # stop.
            for _ in range(2):
                tf_messages.clear()
                self._timeline.play()
                await self.wait_for_publishers_on_topic(
                    node, topic_name, timeout_sec=10.0, per_frame_callback=spin_and_collect
                )
                await self.simulate_until_condition(
                    lambda: self._find_tf_message_with_children(tf_messages, {"raw_deprecated_child"}) is not None,
                    max_frames=120,
                    per_frame_callback=spin_and_collect,
                    failure_message=f"Expected TF message on {topic_name}",
                )
                self._timeline.stop()
                await omni.kit.app.get_app().next_update_async()
                spin_and_collect()

                message = self._find_tf_message_with_children(tf_messages, {"raw_deprecated_child"})
                self._assert_transform(message.transforms[0], "world", (1.0, 0.0, 0.0))
        finally:
            logging.remove_logger(handle)

        self.assertEqual(
            len(compute_occurrences), 1, f"Expected one deprecation compute message: {compute_occurrences}"
        )
        self.assertIn("ROS2PublishTransformTree", compute_occurrences[0])
        self.assertEqual(
            len(console_occurrences), 1, f"Expected one deprecation console warning: {console_occurrences}"
        )

    def _set_tf_aggregation(self, enabled: bool) -> None:
        """Set TF aggregation and restore the extension default when the test ends."""
        import carb.settings

        setting = "/exts/isaacsim.ros2.nodes/tfAggregation/enabled"
        settings = carb.settings.get_settings()
        self.addCleanup(settings.set_bool, setting, True)
        settings.set_bool(setting, enabled)

    def _create_publish_tf_graph(self, graph_path: str, set_values: list, use_impulse: bool = False) -> None:
        """Create a tick -> ROS2PublishTransformTree graph named ``PublishTF`` with the given input values.

        With ``use_impulse`` the graph is driven by an impulse event, so it computes only when triggered.
        """
        tick_type = "omni.graph.action.OnImpulseEvent" if use_impulse else "omni.graph.action.OnPlaybackTick"
        tick_output = "outputs:execOut" if use_impulse else "outputs:tick"
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("Tick", tick_type),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [(f"PublishTF.inputs:{name}", value) for name, value in set_values],
                og.Controller.Keys.CONNECT: [
                    (f"Tick.{tick_output}", "PublishTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                ],
            },
        )

    async def test_manual_mode_direct_publisher(self) -> None:
        """With TF aggregation disabled, the node's own publisher sends the manual transform."""
        from tf2_msgs.msg import TFMessage

        self._set_tf_aggregation(False)

        topic_name = "/tf_manual_mode_direct_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_direct_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        self._create_publish_tf_graph(
            "/ManualModeDirectGraph",
            [
                ("topicName", topic_name),
                ("mode", "Manual"),
                ("manualParentFrameId", "world"),
                ("manualChildFrameId", "direct_manual_child"),
                ("manualTranslation", Gf.Vec3d(0.0, 2.0, 0.0)),
            ],
        )

        message = await self._wait_for_aggregated_tf_message(node, topic_name, tf_messages, {"direct_manual_child"})
        self.assertEqual(len(message.transforms), 1)
        self._assert_transform(message.transforms[0], "world", (0.0, 2.0, 0.0))

    async def test_manual_mode_direct_static_publishes_once(self) -> None:
        """A direct static publisher sends the manual transform once, however often the node computes."""
        import rclpy
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
        from tf2_msgs.msg import TFMessage

        self._set_tf_aggregation(False)

        topic_name = "/tf_static_manual_mode_direct_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_direct_static_tester")
        tf_static_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(node, TFMessage, topic_name, tf_callback, tf_static_qos)

        graph_path = "/ManualModeDirectStaticGraph"
        # An impulse-driven graph computes only when triggered, so each compute below is deterministic.
        self._create_publish_tf_graph(
            graph_path,
            [
                ("topicName", topic_name),
                ("staticPublisher", True),
                ("mode", "Manual"),
                ("manualParentFrameId", "world"),
                ("manualChildFrameId", "direct_static_child"),
                ("manualTranslation", Gf.Vec3d(0.0, 0.0, 3.0)),
            ],
            use_impulse=True,
        )
        impulse = og.Controller.attribute(f"{graph_path}/Tick.state:enableImpulse")

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        async def compute_once() -> None:
            og.Controller.set(impulse, True)
            await omni.kit.app.get_app().next_update_async()
            spin()

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        # The first compute creates the publisher; the second publishes the static transform.
        await compute_once()
        await compute_once()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, {"direct_static_child"}) is not None,
            max_frames=60,
            per_frame_callback=spin,
            failure_message=f"Expected static TF message on {topic_name}",
        )
        message = self._find_tf_message_with_children(tf_messages, {"direct_static_child"})
        self._assert_transform(message.transforms[0], "world", (0.0, 0.0, 3.0))

        # Later computes do not republish the static transform.
        delivered_count = len(tf_messages)
        for _ in range(5):
            await compute_once()
        for _ in range(10):
            await omni.kit.app.get_app().next_update_async()
            spin()
        self.assertEqual(len(tf_messages), delivered_count)

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()

    async def test_manual_inputs_change_between_plays(self) -> None:
        """Changing the manual inputs while stopped takes effect on the next play."""
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_manual_mode_replay_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_replay_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        graph_path = "/ManualModeReplayGraph"
        self._create_publish_tf_graph(
            graph_path,
            [
                ("topicName", topic_name),
                ("mode", "Manual"),
                ("manualParentFrameId", "replay_base"),
                ("manualChildFrameId", "replay_first_child"),
                ("manualTranslation", Gf.Vec3d(1.0, 0.0, 0.0)),
            ],
        )

        message = await self._wait_for_aggregated_tf_message(node, topic_name, tf_messages, {"replay_first_child"})
        self._assert_transform(message.transforms[0], "replay_base", (1.0, 0.0, 0.0))

        og.Controller.set(
            og.Controller.attribute(f"{graph_path}/PublishTF.inputs:manualChildFrameId"), "replay_second_child"
        )
        og.Controller.set(
            og.Controller.attribute(f"{graph_path}/PublishTF.inputs:manualTranslation"), Gf.Vec3d(0.0, 0.0, 2.0)
        )
        tf_messages.clear()

        message = await self._wait_for_aggregated_tf_message(node, topic_name, tf_messages, {"replay_second_child"})
        self.assertEqual(len(message.transforms), 1)
        self._assert_transform(message.transforms[0], "replay_base", (0.0, 0.0, 2.0))
        # Messages from the first play may still be in flight when `tf_messages` is cleared, so only messages
        # delivered after the first updated one (same publisher, in order) must be free of the old child frame.
        first_updated = next(
            index
            for index, m in enumerate(tf_messages)
            if any(t.child_frame_id == "replay_second_child" for t in m.transforms)
        )
        self.assertFalse(
            any(t.child_frame_id == "replay_first_child" for m in tf_messages[first_updated:] for t in m.transforms),
            "Stale child frame published after the inputs changed",
        )

    async def _publish_and_collect_warnings(
        self, graph_path: str, node, topic_name: str, tf_messages: list, expected_children: set[str], warning_text: str
    ) -> list[str]:
        """Play until a TF message with ``expected_children`` arrives and return the matching node warnings."""
        import rclpy

        matching_warnings: list[str] = []

        def spin_and_collect() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)
            for warning in og.Controller.node(f"{graph_path}/PublishTF").get_compute_messages(og.WARNING):
                if warning_text in warning:
                    matching_warnings.append(warning)

        self._timeline.play()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin_and_collect)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, expected_children) is not None,
            max_frames=120,
            per_frame_callback=spin_and_collect,
            failure_message=f"Expected TF message with {sorted(expected_children)} on {topic_name}",
        )
        for _ in range(10):
            await omni.kit.app.get_app().next_update_async()
            spin_and_collect()
        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin_and_collect()
        return matching_warnings

    async def test_manual_mode_warns_for_computed_inputs(self) -> None:
        """Manual mode ignores `parentFrames` and the other computed inputs, warns once, and publishes only its TF."""
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_manual_mode_ignores_computed_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_ignores_computed_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        graph_path = "/ManualModeIgnoresComputedGraph"
        self._create_publish_tf_graph(
            graph_path,
            [
                ("topicName", topic_name),
                ("mode", "Manual"),
                ("manualParentFrameId", "ignored_parent"),
                ("manualChildFrameId", "manual_only_child"),
                ("manualTranslation", Gf.Vec3d(0.0, 2.0, 0.0)),
                ("parentFrames", ["world"]),
                ("childFrames", ["ignored_array_child"]),
                ("translations", [Gf.Vec3d(1.0, 0.0, 0.0)]),
                ("orientations", [Gf.Vec4d(0.0, 0.0, 0.0, 1.0)]),
            ],
        )

        warnings = await self._publish_and_collect_warnings(
            graph_path, node, topic_name, tf_messages, {"manual_only_child"}, "inputs:mode is Manual"
        )

        self.assertEqual(len(warnings), 1, f"Expected one ignored-inputs warning: {warnings}")
        published_children = {t.child_frame_id for m in tf_messages for t in m.transforms}
        self.assertEqual(published_children, {"manual_only_child"})

    async def test_computed_mode_warns_for_manual_inputs(self) -> None:
        """Computed mode ignores the manual frame IDs, warns once, and publishes only the computed transforms."""
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_computed_mode_ignores_manual_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_computed_mode_ignores_manual_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        # `mode` is left at its default, which is Computed.
        graph_path = "/ComputedModeIgnoresManualGraph"
        self._create_publish_tf_graph(
            graph_path,
            [
                ("topicName", topic_name),
                ("parentFrames", ["world"]),
                ("childFrames", ["computed_only_child"]),
                ("translations", [Gf.Vec3d(1.0, 0.0, 0.0)]),
                ("orientations", [Gf.Vec4d(0.0, 0.0, 0.0, 1.0)]),
                ("manualParentFrameId", "ignored_parent"),
                ("manualChildFrameId", "ignored_manual_child"),
            ],
        )

        warnings = await self._publish_and_collect_warnings(
            graph_path, node, topic_name, tf_messages, {"computed_only_child"}, "inputs:mode is Computed"
        )

        self.assertEqual(len(warnings), 1, f"Expected one ignored-inputs warning: {warnings}")
        published_children = {t.child_frame_id for m in tf_messages for t in m.transforms}
        self.assertEqual(published_children, {"computed_only_child"})

    async def test_manual_mode_without_frame_ids_publishes_nothing(self) -> None:
        """Manual mode with a frame ID missing reports an error naming both inputs and publishes nothing."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_manual_mode_missing_ids_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_manual_mode_missing_ids_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        graph_path = "/ManualModeMissingIdsGraph"
        self._create_publish_tf_graph(
            graph_path,
            [("topicName", topic_name), ("mode", "Manual"), ("manualParentFrameId", "only_parent")],
        )

        collect_messages, node_messages = self._make_compute_message_collector(f"{graph_path}/PublishTF", (og.ERROR,))

        def spin_and_collect() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)
            collect_messages()

        self._timeline.play()
        for _ in range(30):
            await omni.kit.app.get_app().next_update_async()
            spin_and_collect()
        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin_and_collect()

        self.assertEqual(len(node_messages), 1, f"Expected one error message: {node_messages}")
        self.assertIn("inputs:manualParentFrameId", node_messages[0])
        self.assertIn("inputs:manualChildFrameId", node_messages[0])
        self.assertEqual(tf_messages, [])

    async def test_mode_switch_while_playing(self) -> None:
        """Changing `mode` while playing switches what is published without stopping the timeline."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        topic_name = "/tf_mode_switch_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_mode_switch_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        graph_path = "/ModeSwitchGraph"
        self._create_publish_tf_graph(
            graph_path,
            [
                ("topicName", topic_name),
                ("parentFrames", ["world"]),
                ("childFrames", ["switch_computed_child"]),
                ("translations", [Gf.Vec3d(1.0, 0.0, 0.0)]),
                ("orientations", [Gf.Vec4d(0.0, 0.0, 0.0, 1.0)]),
                ("manualParentFrameId", "world"),
                ("manualChildFrameId", "switch_manual_child"),
                ("manualTranslation", Gf.Vec3d(0.0, 3.0, 0.0)),
            ],
        )

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, {"switch_computed_child"}) is not None,
            max_frames=120,
            per_frame_callback=spin,
            failure_message=f"Expected the Computed mode TF message on {topic_name}",
        )

        og.Controller.set(og.Controller.attribute(f"{graph_path}/PublishTF.inputs:mode"), "Manual")
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, {"switch_manual_child"}) is not None,
            max_frames=240,
            per_frame_callback=spin,
            failure_message=f"Expected the Manual mode TF message on {topic_name} after the switch",
        )
        message = self._find_tf_message_with_children(tf_messages, {"switch_manual_child"})
        self._assert_transform(message.transforms[0], "world", (0.0, 3.0, 0.0))

        # Once a manual message arrives (same publisher, in order), no computed transform follows it.
        first_manual = next(
            index
            for index, m in enumerate(tf_messages)
            if any(t.child_frame_id == "switch_manual_child" for t in m.transforms)
        )
        self.assertFalse(
            any(t.child_frame_id == "switch_computed_child" for m in tf_messages[first_manual:] for t in m.transforms),
            "Computed transform published after the switch to Manual mode",
        )

        # Switching back rebuilds the computed publisher; it must not reuse the state left by Manual mode.
        og.Controller.set(og.Controller.attribute(f"{graph_path}/PublishTF.inputs:mode"), "Computed")
        tf_messages.clear()
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, {"switch_computed_child"}) is not None,
            max_frames=240,
            per_frame_callback=spin,
            failure_message=f"Expected the Computed mode TF message on {topic_name} after switching back",
        )
        first_computed = next(
            index
            for index, m in enumerate(tf_messages)
            if any(t.child_frame_id == "switch_computed_child" for t in m.transforms)
        )
        self.assertFalse(
            any(t.child_frame_id == "switch_manual_child" for m in tf_messages[first_computed:] for t in m.transforms),
            "Manual transform published after the switch back to Computed mode",
        )

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()

    async def test_compute_transform_tree_frame_names_pipeline(self) -> None:
        """Frame names set on OgnIsaacComputeTransformTree reach the published TF without a manual transform."""
        import rclpy
        from tf2_msgs.msg import TFMessage

        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        stage_utils.define_prim("/World/Xform", "Xform")
        XformPrim("/World/Xform", translations=[7.5, 7.25, 0.0], reset_xform_op_properties=True)
        await omni.kit.app.get_app().next_update_async()

        topic_name = "/tf_frame_names_pipeline_test"
        tf_messages = []

        def tf_callback(data: TFMessage) -> None:
            tf_messages.append(data)

        node = self.create_node("tf_frame_names_pipeline_tester")
        self.create_subscription(node, TFMessage, topic_name, tf_callback, get_qos_profile())

        og.Controller.edit(
            {"graph_path": "/FrameNamesPipelineGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ComputeTF", "isaacsim.core.nodes.IsaacComputeTransformTree"),
                    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("PublishTF.inputs:topicName", topic_name),
                    ("ComputeTF.inputs:targetPrims", [usdrt.Sdf.Path("/World/Xform")]),
                    ("ComputeTF.inputs:parentFrameName", "dad"),
                    ("ComputeTF.inputs:childFrameNames", ["child"]),
                ],
                og.Controller.Keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ComputeTF.inputs:execIn"),
                    ("ComputeTF.outputs:execOut", "PublishTF.inputs:execIn"),
                    ("ComputeTF.outputs:parentFrames", "PublishTF.inputs:parentFrames"),
                    ("ComputeTF.outputs:childFrames", "PublishTF.inputs:childFrames"),
                    ("ComputeTF.outputs:translations", "PublishTF.inputs:translations"),
                    ("ComputeTF.outputs:orientations", "PublishTF.inputs:orientations"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                ],
            },
        )

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        self._timeline.play()
        await omni.kit.app.get_app().next_update_async()
        await self.wait_for_publishers_on_topic(node, topic_name, timeout_sec=10.0, per_frame_callback=spin)
        await self.simulate_until_condition(
            lambda: self._find_tf_message_with_children(tf_messages, {"child"}) is not None,
            max_frames=120,
            per_frame_callback=spin,
            failure_message=f"Expected TF message with the renamed child frame on {topic_name}",
        )
        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        spin()

        message = self._find_tf_message_with_children(tf_messages, {"child"})
        self.assertEqual(len(message.transforms), 1)
        self._assert_transform(message.transforms[0], "dad", (7.5, 7.25, 0.0))
