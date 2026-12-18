# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Receive CUDA-backed images from the camera test running in a separate Kit process."""

import sys

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def main(topic: str) -> None:
    """Validate the backend and size of consecutive frames, including the first one."""
    received = 0

    def check_frame(image: Image) -> None:
        nonlocal received
        backend = getattr(image.data, "backend_type", "cpu")
        if backend != "cuda":
            raise RuntimeError(f"Frame {received + 1} on {topic} used backend {backend!r}, expected 'cuda'")
        if (
            (image.width, image.height) != (1920, 1080)
            or not image.step
            or len(image.data) != image.step * image.height
        ):
            raise RuntimeError(f"Invalid {image.width}x{image.height} image with {len(image.data)} bytes")
        if received == 0 and len(image.data.to_bytes()) != len(image.data):
            raise RuntimeError("Could not materialize the complete CUDA payload")
        received += 1

    with rclpy.init():
        node = rclpy.create_node("native_image_ipc_subscriber")
        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
            node.create_subscription(Image, topic, check_frame, qos, acceptable_buffer_backends="cuda")
            while received < 3:
                rclpy.spin_once(node)
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main(sys.argv[1])
