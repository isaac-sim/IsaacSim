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

"""Benchmark Nova Carter ROS rig for simulation RTF stability (windowed sim vs wall clock).

Uses the same Nova_Carter_ROS sensor setup and ROS drive as benchmark_robots_nova_carter_ros2.py: each
robot's drive graph consumes one Twist on a run-scoped topic, chosen so its differential controller commands
the left and right wheels at 0 and 5 rad/s (an arc). RTF is measured by
isaacsim.benchmark.services ``rtf_stability`` / ``app_frametime`` recorders.
"""

import argparse
import traceback
import uuid

parser = argparse.ArgumentParser()
parser.add_argument("--num-robots", type=int, default=1, help="Number of robots")
parser.add_argument(
    "--enable-3d-lidar", type=int, default=0, choices=range(0, 1 + 1), help="Number of 3D lidars to enable, per robot."
)
parser.add_argument(
    "--enable-2d-lidar",
    type=int,
    default=2,
    choices=range(0, 2 + 1),
    help="Number of 2D lidars to enable, per robot (default 2 for customer-style workload).",
)
parser.add_argument(
    "--enable-hawks",
    type=int,
    default=2,
    choices=range(0, 4 + 1),
    help="Number of Hawk camera stereo pairs to enable, per robot (default 2).",
)
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument("--num-frames", type=int, default=600, help="Number of frames to run benchmark for")
parser.add_argument("--gpu-frametime", action="store_true", help="Enable GPU frametime measurement")
parser.add_argument("--non-headless", action="store_false", help="Run with GUI - nonheadless mode")
parser.add_argument("--viewport-updates", action="store_false", help="Enable viewport updates when headless")
parser.add_argument(
    "--backend-type",
    default="OmniPerfKPIFile",
    choices=["LocalLogMetrics", "JSONFileMetrics", "OsmoKPIFile", "OmniPerfKPIFile"],
    help="Benchmarking backend, defaults",
)
parser.add_argument(
    "--tick-rate",
    type=float,
    default=10.0,
    help="Tick rate for camera sensors (Hz). 0.0 means default rate.",
)
parser.add_argument(
    "--rtf-window-ms",
    type=float,
    default=100.0,
    help="Wall-clock window size (ms) for each RTF stability sample (carb setting).",
)
parser.add_argument(
    "--rtf-export-samples",
    action="store_true",
    help="If set, emit ListMeasurement of all windowed RTF samples (larger KPI output).",
)
parser.add_argument(
    "--physics-dt",
    type=float,
    default=1.0 / 60.0,
    help="Physics simulation timestep in seconds (SimulationManager.setup_simulation dt). Default: 1/60 s.",
)

args, unknown = parser.parse_known_args()

n_robot = args.num_robots
enable_3d_lidar = args.enable_3d_lidar
enable_2d_lidar = args.enable_2d_lidar
enable_hawks = args.enable_hawks
n_gpu = args.num_gpus
n_frames = args.num_frames
gpu_frametime = args.gpu_frametime
headless = args.non_headless
viewport_updates = args.viewport_updates
tick_rate = args.tick_rate
rtf_window_ms = args.rtf_window_ms
rtf_export_samples = args.rtf_export_samples
physics_dt = args.physics_dt
if physics_dt <= 0.0:
    raise SystemExit("--physics-dt must be positive")

import numpy as np
from isaacsim import SimulationApp

simulation_app = SimulationApp(
    {
        "headless": headless,
        "max_gpu_count": n_gpu,
        "disable_viewport_updates": viewport_updates,
    }
)

import carb
import omni
import omni.graph.core as og
import omni.kit.test
from isaacsim.core.experimental.utils.stage import get_current_stage
from isaacsim.core.rendering_manager import RenderingManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from pxr import Usd, UsdGeom

carb.settings.get_settings().set_float(
    "/exts/isaacsim.benchmark.services/rtf_stability/window_wall_ms", float(rtf_window_ms)
)
carb.settings.get_settings().set_bool(
    "/exts/isaacsim.benchmark.services/rtf_stability/export_window_samples", bool(rtf_export_samples)
)

enable_extension("isaacsim.benchmark.services")

from benchmark_workloads.robots import check_robot_inventory, measured_physics_steps
from isaacsim.benchmark.services import DEFAULT_RECORDERS, BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import play_fixed_updates
from isaacsim.benchmark.services.validation_capture import check_products, collect_robot_endpoints, describe_product
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import (
    prime_twist_command,
    read_graph_render_products,
    sequence_drive_graph,
    viewport_products,
)

recorders = list(DEFAULT_RECORDERS) + ["rtf_stability", "physics_step_interval"]
if gpu_frametime:
    recorders.append("gpu_frametime")

benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_sim_stability_nova_carter",
    workflow_metadata={
        "metadata": [
            {"name": "num_hawks", "data": enable_hawks},
            {"name": "num_2d_lidars", "data": enable_2d_lidar},
            {"name": "num_3d_lidars", "data": enable_3d_lidar},
            {"name": "num_robots", "data": n_robot},
            {"name": "tick_rate_hz", "data": tick_rate},
            {"name": "rtf_window_wall_ms", "data": rtf_window_ms},
            {"name": "rtf_export_window_samples", "data": rtf_export_samples},
            {"name": "physics_dt_s", "data": physics_dt},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
    recorders=recorders,
)

benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

enable_extension("isaacsim.ros2.bridge")
import rclpy
from geometry_msgs.msg import Twist

omni.kit.app.get_app().update()

# The command publisher is created at the measurement boundary (prime_twist_command).
rclpy.init()
node = rclpy.create_node("cmd_vel_publisher")
cmd_vel_pub = None
# A run-scoped command topic isolates the drive graphs from other publishers, including CI jobs sharing a ROS domain.
command_topic = "benchmark_" + uuid.uuid4().hex + "/cmd_vel"
# Wheel speeds (left, right) in rad/s the drive command maps to: one wheel turning, so the robots drive small arcs.
WHEEL_TARGETS_RADPS = (0.0, 5.0)

robot_path = "/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
scene_path = "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"

benchmark.fully_load_stage(benchmark.assets_root_path + scene_path)

with Usd.EditContext(get_current_stage(), get_current_stage().GetRootLayer()):
    get_current_stage().SetEndTimeCode(1000000.0)

stage = omni.usd.get_context().get_stage()
SimulationManager.setup_simulation(dt=physics_dt)
RenderingManager.set_dt(1.0 / 60.0)
set_camera_view(eye=[-6, -15.5, 6.5], target=[-6, 10.5, -1], camera_prim_path="/OmniverseKit_Persp")

LIDAR_2D_RENDER_PRODUCT_NODES = [
    "/chassis_link/sensors/front_RPLidar/ROS_Lidar/RenderProduct",
    "/chassis_link/sensors/rear_RPLidar/ROS_Lidar/RenderProduct",
]
LIDAR_3D_RENDER_PRODUCT_NODES = ["/chassis_link/sensors/XT_32/ROS_LidarRTX/RenderProduct"]
# One entry per Hawk stereo pair, holding the left and right image render products.
HAWK_RENDER_PRODUCT_NODES = [
    [
        "/chassis_link/sensors/front_hawk/left/ROS_Camera_Left/left_camera_render_product",
        "/chassis_link/sensors/front_hawk/right/ROS_Camera_Right/right_camera_render_product",
    ],
    [
        "/chassis_link/sensors/left_hawk/left/ROS_Camera_Left/left_camera_render_product",
        "/chassis_link/sensors/left_hawk/right/ROS_Camera_Right/right_camera_render_product",
    ],
    [
        "/chassis_link/sensors/right_hawk/left/ROS_Camera_Left/left_camera_render_product",
        "/chassis_link/sensors/right_hawk/right/ROS_Camera_Right/right_camera_render_product",
    ],
    [
        "/chassis_link/sensors/back_hawk/left/ROS_Camera_Left/left_camera_render_product",
        "/chassis_link/sensors/back_hawk/right/ROS_Camera_Right/right_camera_render_product",
    ],
]
# Camera info and Owl cameras are outside this benchmark's sensor suite, and the rig enables some of
# them by default, so they are switched off explicitly.
UNUSED_RENDER_PRODUCT_NODES = [
    "/chassis_link/sensors/front_hawk/ROS_Camera_Info/left_camera_render_product",
    "/chassis_link/sensors/front_hawk/ROS_Camera_Info/right_camera_render_product",
    "/chassis_link/sensors/left_hawk/ROS_Camera_Info/left_camera_render_product",
    "/chassis_link/sensors/left_hawk/ROS_Camera_Info/right_camera_render_product",
    "/chassis_link/sensors/right_hawk/ROS_Camera_Info/left_camera_render_product",
    "/chassis_link/sensors/right_hawk/ROS_Camera_Info/right_camera_render_product",
    "/chassis_link/sensors/back_hawk/ROS_Camera_Info/left_camera_render_product",
    "/chassis_link/sensors/back_hawk/ROS_Camera_Info/right_camera_render_product",
    "/chassis_link/sensors/front_owl/ROS_Camera/isaac_create_render_product",
    "/chassis_link/sensors/left_owl/ROS_Camera/isaac_create_render_product",
    "/chassis_link/sensors/right_owl/ROS_Camera/isaac_create_render_product",
    "/chassis_link/sensors/back_owl/ROS_Camera/isaac_create_render_product",
]

robots = []
positions = []
robot_paths = []
sensor_nodes = []
for robot_idx in range(n_robot):
    robot_prim_path = "/Robots/Robot_" + str(robot_idx)
    robot_usd_path = benchmark.assets_root_path + robot_path
    MAX_IN_LINE = 10
    robot_position = np.array([-2 * (robot_idx % MAX_IN_LINE), -2 * np.floor(robot_idx / MAX_IN_LINE), 0])
    current_robot = WheeledRobot(
        prim_path=robot_prim_path,
        wheel_dof_names=["joint_wheel_left", "joint_wheel_right"],
        create_robot=True,
        usd_path=robot_usd_path,
        position=robot_position,
    )

    omni.kit.app.get_app().update()
    omni.kit.app.get_app().update()

    # Each tick the drive graph subscribes, computes wheel targets, and writes them; it owns the wheels.
    drive_graph = robot_prim_path + "/differential_drive"
    og.Controller.attribute(drive_graph + "/ros2_subscribe_twist.inputs:topicName").set(command_topic)
    og.Controller.attribute(drive_graph + "/node_namespace.inputs:value").set("/")
    sequence_drive_graph(
        drive_graph, ("ros2_subscribe_twist", "differential_controller_01", "articulation_controller_01")
    )

    for lidar_idx, render_product_node in enumerate(LIDAR_2D_RENDER_PRODUCT_NODES):
        og.Controller.attribute(f"{robot_prim_path}{render_product_node}.inputs:enabled").set(
            lidar_idx < enable_2d_lidar
        )
        if lidar_idx < enable_2d_lidar:
            sensor_nodes.append(robot_prim_path + render_product_node)

    for lidar_idx, render_product_node in enumerate(LIDAR_3D_RENDER_PRODUCT_NODES):
        og.Controller.attribute(f"{robot_prim_path}{render_product_node}.inputs:enabled").set(
            lidar_idx < enable_3d_lidar
        )
        if lidar_idx < enable_3d_lidar:
            sensor_nodes.append(robot_prim_path + render_product_node)

    for hawk_idx, hawk_render_product_nodes in enumerate(HAWK_RENDER_PRODUCT_NODES):
        for render_product_node in hawk_render_product_nodes:
            og.Controller.attribute(f"{robot_prim_path}{render_product_node}.inputs:enabled").set(
                hawk_idx < enable_hawks
            )
            if hawk_idx < enable_hawks:
                sensor_nodes.append(robot_prim_path + render_product_node)

    for render_product_node in UNUSED_RENDER_PRODUCT_NODES:
        og.Controller.attribute(f"{robot_prim_path}{render_product_node}.inputs:enabled").set(False)

    robots.append(current_robot)
    positions.append(robot_position)
    robot_paths.append(robot_prim_path)

if tick_rate > 0:
    for robot_idx in range(n_robot):
        robot_prim_path = "/Robots/Robot_" + str(robot_idx)
        robot_prim = stage.GetPrimAtPath(robot_prim_path)
        for prim in Usd.PrimRange(robot_prim):
            if prim.IsA(UsdGeom.Camera):
                prim.ApplyAPI("OmniSensorAPI")
                prim.GetAttribute("omni:sensor:tickRate").Set(tick_rate)

carb.settings.get_settings().set_bool("/exts/isaacsim.ros2.bridge/publish_without_verification", True)

timeline = omni.timeline.get_timeline_interface()
# Rig graphs create their render products on playback ticks. Play an exact number of
# setup updates, then keep physics paused while loading drains.
play_fixed_updates(2)

for robot, position in zip(robots, positions):
    robot.initialize()
    robot.set_default_state(position=position)
    robot.set_joints_default_state(
        positions=robot.get_joint_positions(), velocities=np.zeros(robot.num_dof), efforts=np.zeros(robot.num_dof)
    )
    # Hold the robots at rest through readiness and the fixed warmup.
    robot.post_reset()
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))

omni.kit.app.get_app().update()
omni.kit.app.get_app().update()


def drive_command(controller_node: str) -> tuple[list[float], list[float]]:
    """Return the Twist whose differential-drive inverse is ``WHEEL_TARGETS_RADPS``.

    Args:
        controller_node: Differential controller node of the rig, whose wheel geometry is used.

    Returns:
        Linear and angular velocity of the Twist.

    Raises:
        RuntimeError: If the controller has no wheel geometry.
    """
    radius = og.Controller.attribute(controller_node + ".inputs:wheelRadius").get()
    distance = og.Controller.attribute(controller_node + ".inputs:wheelDistance").get()
    if not (radius > 0 and distance > 0):
        raise RuntimeError(f"Drive controller has no wheel geometry: radius {radius}, distance {distance}")
    left, right = WHEEL_TARGETS_RADPS
    return [radius * (left + right) / 2.0, 0.0, 0.0], [0.0, 0.0, radius * (right - left) / distance]


start_wheel_positions = []


def start_commands() -> None:
    """Record the wheel angles, then queue the drive command for the first measured tick."""
    global cmd_vel_pub
    start_wheel_positions[:] = [np.asarray(robot.get_wheel_positions(), dtype=np.float64) for robot in robots]
    command = Twist()
    command.linear.x, command.linear.y, command.linear.z = COMMAND_LINEAR
    command.angular.x, command.angular.y, command.angular.z = COMMAND_ANGULAR
    cmd_vel_pub, _ = prime_twist_command(
        node, [path + "/differential_drive/ros2_subscribe_twist" for path in robot_paths], command, topic=command_topic
    )


def collect_validation(report: ValidationReport) -> None:
    """Record robot end states, check that every robot drove, then that the rig sensors kept their mounting.

    Args:
        report: Validation report.
    """
    collect_robot_endpoints(report, robots, len(robots), wheel_targets=list(WHEEL_TARGETS_RADPS))
    for index, (path, robot, start) in enumerate(zip(robot_paths, robots, start_wheel_positions, strict=True)):
        # The drive graph consumed the Twist and its controller commands the right wheel forward.
        subscriber = path + "/differential_drive/ros2_subscribe_twist"
        consumed = np.allclose(
            og.Controller.attribute(subscriber + ".outputs:linearVelocity").get(), COMMAND_LINEAR
        ) and np.allclose(og.Controller.attribute(subscriber + ".outputs:angularVelocity").get(), COMMAND_ANGULAR)
        command = np.asarray(
            og.Controller.attribute(
                path + "/differential_drive/differential_controller_01.outputs:velocityCommand"
            ).get(),
            dtype=np.float64,
        )
        driving = command.shape == (2,) and bool(np.isfinite(command).all()) and command[1] > abs(command[0])
        report.check(
            f"robot_{index}_ros_driven",
            bool(consumed and driving),
            f"Twist consumed: {consumed}; wheel command: {command}",
        )
        # The right wheel must have turned during measurement.
        turned = np.asarray(robot.get_wheel_positions(), dtype=np.float64) - start
        for side, value in zip(("left", "right"), turned):
            report.metrics[f"robot_{index}_{side}_wheel_rotation_rad"] = float(value)
        report.check(
            f"robot_{index}_wheels_turned",
            bool(turned.shape == (2,) and np.isfinite(turned).all() and turned[1] > 0.1),
            f"Wheel rotation during measurement: {turned}",
        )
    steps = measured_physics_steps(benchmark)
    report.metrics["measured_physics_steps"] = steps
    report.check("physics_executed", steps > 0, "No physics step during measurement")
    check_robot_inventory(report, stage, "/Robots", [f"/Robots/Robot_{index}" for index in range(len(robots))])
    check_products(report, stage, rig_products)


exit_code = 1
try:
    COMMAND_LINEAR, COMMAND_ANGULAR = drive_command(robot_paths[0] + "/differential_drive/differential_controller_01")
    stage = omni.usd.get_context().get_stage()
    rig_paths = read_graph_render_products(sensor_nodes)
    rig_products = [
        describe_product(stage, path, node.split("/chassis_link/")[0] + "/chassis_link")
        for node, path in zip(sensor_nodes, rig_paths)
    ]
    expected_products = rig_paths + viewport_products(not (headless and viewport_updates))
    benchmark.finish_loading(expected_products, before_benchmark=start_commands)

    for _ in range(1, n_frames):
        omni.kit.app.get_app().update()

    finish_validation(
        benchmark,
        {
            "scene": scene_path,
            "robot": robot_path,
            "num_robots": len(robots),
            "num_frames": n_frames,
            "num_3d_lidars": enable_3d_lidar,
            "num_2d_lidars": enable_2d_lidar,
            "num_hawks": enable_hawks,
            "physics_dt_s": physics_dt,
            "products": rig_products,
        },
        collect_validation,
    )
    exit_code = 0
except Exception:
    # The app exits with the failure code on close, before an exception could print.
    traceback.print_exc()
    raise
finally:
    node.destroy_node()
    rclpy.shutdown()

    # Close the stage before stopping the timeline. A stop rebuilds every camera view and renders it once more while
    # the previous views are still allocated, about 200 MiB per Hawk camera: with 2 robots this runs a 16 GB GPU out
    # of memory. Metrics and validation are written by now.
    context = omni.usd.get_context()
    if context.can_close_stage():
        context.close_stage()
    timeline.stop()
    simulation_app.close(exit_code=exit_code)
