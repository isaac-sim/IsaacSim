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

"""Verify nanosecond precision in published image and point-cloud headers."""

from __future__ import annotations

import struct

import omni.graph.core as og
from isaacsim.ros2.core.impl.ros2_test_case import ROS2TestCase


class TestTimestampPrecision(ROS2TestCase):
    """Check timestamp conversion through native publishers and ROS subscriptions."""

    async def test_adjacent_nanosecond_timestamps(self) -> None:
        """Preserve adjacent timestamps and second boundaries in both sensor message types."""
        import rclpy
        from sensor_msgs.msg import Image, PointCloud2

        received: dict[tuple[str, int], int] = {}

        def receive_image(message: Image) -> None:
            stamp = message.header.stamp
            received[("image", int(message.data[0]))] = stamp.sec * 1_000_000_000 + stamp.nanosec

        def receive_points(message: PointCloud2) -> None:
            stamp = message.header.stamp
            tag = int(struct.unpack_from("<f", bytes(message.data))[0])
            received[("points", tag)] = stamp.sec * 1_000_000_000 + stamp.nanosec

        node = self.create_node("test_timestamp_precision")
        self.create_subscription(node, Image, "timestamp_precision_image", receive_image, 10)
        self.create_subscription(node, PointCloud2, "timestamp_precision_points", receive_points, 10)

        def spin() -> None:
            rclpy.spin_once(node, timeout_sec=0.01)

        keys = og.Controller.Keys
        graph_path = "/TimestampPrecision"
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnTick", "omni.graph.action.OnTick"),
                    ("Image", "isaacsim.ros2.bridge.ROS2PublishImage"),
                    ("Points", "isaacsim.ros2.bridge.ROS2PublishPointCloud"),
                ],
                keys.CONNECT: [
                    ("OnTick.outputs:tick", "Image.inputs:execIn"),
                    ("OnTick.outputs:tick", "Points.inputs:execIn"),
                ],
                keys.SET_VALUES: [
                    ("Image.inputs:topicName", "timestamp_precision_image"),
                    ("Image.inputs:width", 1),
                    ("Image.inputs:height", 1),
                    ("Image.inputs:encoding", "rgb8"),
                    ("Image.inputs:data", [0, 2, 3]),
                    ("Image.inputs:timeStamp", 1.0),
                    ("Points.inputs:topicName", "timestamp_precision_points"),
                    ("Points.inputs:data", [(0.0, 2.0, 3.0)]),
                    ("Points.inputs:timeStamp", 1.0),
                ],
            },
        )
        self._timeline.play()
        for topic in ("/timestamp_precision_image", "/timestamp_precision_points"):
            await self.wait_for_publishers_on_topic(node, topic, per_frame_callback=spin)

        # Tags in the payload distinguish each case from messages still queued by DDS.
        # 533333333 ns scales to 533333332.99999994 in binary double precision.
        for tag, nanoseconds in enumerate((533333332, 533333333, 999999999, 1000000000, 1000000001), 1):
            with self.subTest(nanoseconds=nanoseconds):
                for publisher in ("Image", "Points"):
                    og.Controller.attribute(f"{graph_path}/{publisher}.inputs:timeStamp").set(nanoseconds / 1e9)
                og.Controller.attribute(f"{graph_path}/Image.inputs:data").set([tag, 2, 3])
                og.Controller.attribute(f"{graph_path}/Points.inputs:data").set([(float(tag), 2.0, 3.0)])
                await self.simulate_until_condition(
                    lambda: all((kind, tag) in received for kind in ("image", "points")),
                    max_frames=120,
                    per_frame_callback=spin,
                    failure_message=f"Missing sensor messages for timestamp case {nanoseconds}",
                )
                for kind in ("image", "points"):
                    self.assertEqual(received[(kind, tag)], nanoseconds, kind)
