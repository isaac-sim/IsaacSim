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

"""Spin the Clearpath Dingo-D (DD100) in place while its ZED X stereo camera publishes over ROS 2.

The camera publishes ``sensors/camera_0/{left,right}/image_rect_color``, ``sensors/camera_0/{left,right}/camera_info``,
``sensors/camera_0/color/image``, and ``sensors/camera_0/depth/image``.
"""

import argparse
import sys

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="Dingo-D Stereo Example")
parser.add_argument("--test", action="store_true")
args, unknown = parser.parse_known_args()

simulation_app = SimulationApp({"renderer": "RealTimePathTracing", "headless": False})
import carb
import isaacsim.core.experimental.utils.app as app_utils
import omni.usd
from isaacsim.core.experimental.utils.app import enable_extension
from isaacsim.core.experimental.utils.stage import is_stage_loading
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.storage.native import get_assets_root_path

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

assets_root_path = get_assets_root_path()
if assets_root_path is None:
    carb.log_error("Could not find Isaac Sim assets folder")
    simulation_app.close(exit_code=1)
    sys.exit(1)

omni.usd.get_context().open_stage(assets_root_path + "/Isaac/Samples/ROS2/Scenario/dd100_warehouse_navigation.usda")
simulation_app.update()
print("Loading stage...")
while is_stage_loading():
    simulation_app.update()
print("Loading Complete")

camera_graph_path = (
    "/World/dd100/Geometry/base_link/chassis_link/front_0_mount/post_0_link/post_0_mount/"
    "camera_0_camera_link/ROS_Camera"
)
if not omni.usd.get_context().get_stage().GetPrimAtPath(camera_graph_path).IsValid():
    carb.log_error(f"Stereo camera graph not found: {camera_graph_path}")
    simulation_app.close(exit_code=1)
    sys.exit(1)

SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")
app_utils.play()
simulation_app.update()

# Simulate for one second to let the robot settle.
for _ in range(60):
    simulation_app.update()

# If a system rclpy is sourced, it is imported. Otherwise the rclpy libraries shipped with Isaac Sim are used.
import rclpy
from geometry_msgs.msg import Twist

rclpy.init()
node = rclpy.create_node("dd100_stereo")
publisher = node.create_publisher(Twist, "cmd_vel", 10)

frame = 0
while simulation_app.is_running():
    simulation_app.update()
    if frame % 2 == 0:
        message = Twist()
        message.angular.z = 0.5  # spin in place
        publisher.publish(message)
    if args.test and frame >= 120:
        break
    frame += 1

node.destroy_node()
rclpy.shutdown()
app_utils.stop()
simulation_app.close()
