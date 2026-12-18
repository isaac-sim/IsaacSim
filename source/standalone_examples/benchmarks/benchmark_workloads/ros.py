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

"""ROS 2 end-state checks: drive commands consumed and sensor topics publishing."""

from __future__ import annotations

import time
from collections.abc import Sequence
from typing import Any

import numpy as np


def check_ros_driven(
    report: Any,
    subscriber_paths: Sequence[str],
    controller_paths: Sequence[str],
    linear: Sequence[float],
    angular: Sequence[float],
) -> None:
    """Check that every robot consumed the ROS Twist command and its controller drove the wheels.

    Rotation in place commands the left wheel backward and the right wheel forward.

    Args:
        report: Validation report.
        subscriber_paths: Twist subscriber node per robot.
        controller_paths: Differential controller node per robot.
        linear: Published linear velocity.
        angular: Published angular velocity.

    Example:

    .. code-block:: python

        from benchmark_workloads import ros

        ros.check_ros_driven(report, subscribers, controllers, linear=[0.0, 0.0, 0.0], angular=[0.0, 0.0, 1.0])
    """
    import omni.graph.core as og

    for index, (subscriber, controller) in enumerate(zip(subscriber_paths, controller_paths, strict=True)):
        consumed = np.allclose(
            og.Controller.attribute(subscriber + ".outputs:linearVelocity").get(), linear
        ) and np.allclose(og.Controller.attribute(subscriber + ".outputs:angularVelocity").get(), angular)
        command = np.asarray(og.Controller.attribute(controller + ".outputs:velocityCommand").get(), dtype=np.float64)
        rotating = command.shape == (2,) and bool(np.isfinite(command).all()) and command[0] < 0 < command[1]
        report.check(
            f"robot_{index}_ros_driven",
            bool(consumed and rotating),
            f"Twist consumed: {consumed}; wheel command: {command}",
        )


def count_fresh_messages(
    report: Any, node: Any, topics: Sequence[str], message_type: Any, *, timeout_seconds: float = 60.0
) -> None:
    """Resume the simulation after the end state was captured and count new messages per topic.

    Subscriptions are created now, so every counted message was published after measurement.
    Messages are not deserialized: their structure is covered by the ROS 2 bridge tests.

    Args:
        report: Validation report; the timeline is paused again on return.
        node: ``rclpy`` node that owns the subscriptions.
        topics: Absolute topic names.
        message_type: ROS message type of the topics.
        timeout_seconds: Wall-clock budget.

    Example:

    .. code-block:: python

        from sensor_msgs.msg import PointCloud2
        from benchmark_workloads import ros

        ros.count_fresh_messages(report, node, ["/lidar_0/point_cloud"], PointCloud2)
    """
    import omni.kit.app
    import omni.timeline
    import rclpy
    from rclpy.qos import qos_profile_sensor_data

    counts = dict.fromkeys(topics, 0)

    def counter(topic: str) -> Any:
        """Create a callback that counts the messages received on one topic."""

        def receive(_message: bytes) -> None:
            """Count one received message."""
            counts[topic] += 1

        return receive

    subscriptions = [
        node.create_subscription(message_type, topic, counter(topic), qos_profile_sensor_data, raw=True)
        for topic in topics
    ]
    timeline = omni.timeline.get_timeline_interface()
    deadline = time.monotonic() + timeout_seconds
    try:
        timeline.play()
        timeline.commit()
        while min(counts.values()) < 1 and time.monotonic() < deadline:
            omni.kit.app.get_app().update()
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        timeline.pause()
        timeline.commit()
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
    for index, topic in enumerate(topics):
        report.metrics[f"ros_topic_{index}_fresh_messages"] = counts[topic]
        report.check(f"ros_topic_{index}_publishes", counts[topic] >= 1, f"No message on {topic}")
