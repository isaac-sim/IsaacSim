# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Benchmark Nova Carter robot simulation performance."""

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--num-robots", type=int, default=1, help="Number of robots")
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

args, unknown = parser.parse_known_args()

n_robot = args.num_robots
n_gpu = args.num_gpus
n_frames = args.num_frames
gpu_frametime = args.gpu_frametime
headless = args.non_headless
viewport_updates = args.viewport_updates

import numpy as np
from isaacsim import SimulationApp

simulation_app = SimulationApp(
    {"headless": headless, "max_gpu_count": n_gpu, "disable_viewport_updates": viewport_updates}
)

import carb
import omni
import omni.kit.test
from isaacsim.core.api import PhysicsContext
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.wheeled_robots.robots import WheeledRobot

enable_extension("isaacsim.benchmark.services")
from benchmark_workloads.robots import check_robot_inventory
from isaacsim.benchmark.services import DEFAULT_RECORDERS, BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
from isaacsim.benchmark.services.validation_capture import collect_robot_endpoints
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import viewport_products

# Create the benchmark
# Define recorders to use, use default set, other combinations, or custom data recorders
recorders = DEFAULT_RECORDERS + ["gpu_frametime"] if gpu_frametime else DEFAULT_RECORDERS
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_robots_nova_carter",
    workflow_metadata={
        "metadata": [
            {"name": "num_robots", "data": n_robot},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
    recorders=recorders,
)
benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

robot_path = "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd"
scene_path = "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
benchmark.fully_load_stage(benchmark.assets_root_path + scene_path)
stage = omni.usd.get_context().get_stage()
PhysicsContext(physics_dt=1.0 / 60.0)
set_camera_view(eye=[-6, -15.5, 6.5], target=[-6, 10.5, -1], camera_prim_path="/OmniverseKit_Persp")

robots = []
positions = []
for i in range(n_robot):
    robot_prim_path = "/Robots/Robot_" + str(i)
    robot_usd_path = benchmark.assets_root_path + robot_path
    # position the robot
    MAX_IN_LINE = 10
    robot_position = np.array([-2 * (i % MAX_IN_LINE), -2 * np.floor(i / MAX_IN_LINE), 0])
    current_robot = WheeledRobot(
        prim_path=robot_prim_path,
        wheel_dof_names=["joint_wheel_left", "joint_wheel_right"],
        create_robot=True,
        usd_path=robot_usd_path,
        position=robot_position,
    )

    omni.kit.app.get_app().update()
    omni.kit.app.get_app().update()

    robots.append(current_robot)
    positions.append(robot_position)

timeline = omni.timeline.get_timeline_interface()
# Physics views without playback: robots cannot move until the fixed warmup.
initialize_simulation()

for robot, position in zip(robots, positions):
    robot.initialize()
    robot.set_default_state(position=position)
    robot.set_joints_default_state(
        positions=robot.get_joint_positions(), velocities=np.zeros(robot.num_dof), efforts=np.zeros(robot.num_dof)
    )
    # Hold the robots at rest through readiness and the fixed warmup.
    robot.post_reset()
    robot.apply_wheel_actions(ArticulationAction(joint_velocities=np.zeros(2)))

omni.kit.app.get_app().update()
omni.kit.app.get_app().update()


def start_commands() -> None:
    """Start the robots rotating in place, so as not to run into each other, at the measurement boundary."""
    for robot in robots:
        robot.apply_wheel_actions(
            ArticulationAction(joint_positions=None, joint_efforts=None, joint_velocities=5 * np.array([0, 1]))
        )


def collect_validation(report: ValidationReport) -> None:
    """Record the robot end states and their wheel tracking without stepping.

    Args:
        report: Validation report.
    """
    collect_robot_endpoints(report, robots, n_robot, wheel_targets=[0.0, 5.0])
    check_robot_inventory(
        report, omni.usd.get_context().get_stage(), "/Robots", [f"/Robots/Robot_{i}" for i in range(n_robot)]
    )


exit_code = 1
try:
    benchmark.finish_loading(viewport_products(not (headless and viewport_updates)), before_benchmark=start_commands)

    for _ in range(1, n_frames):
        omni.kit.app.get_app().update()

    finish_validation(
        benchmark,
        {"scene": scene_path, "robot": robot_path, "num_robots": n_robot, "num_frames": n_frames},
        collect_validation,
    )
    exit_code = 0
finally:
    timeline.stop()
    simulation_app.close(exit_code=exit_code)
