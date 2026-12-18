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

"""Benchmark EvoBot robot simulation performance."""

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--num-robots", nargs="+", type=int, default=[1, 10, 20], help="Number of robots per phase")
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument("--num-frames", type=int, default=600, help="Number of frames to run benchmark for")
parser.add_argument("--non-headless", action="store_false", help="Run with GUI - nonheadless mode")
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
headless = args.non_headless

import numpy as np
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": headless, "max_gpu_count": n_gpu, "disable_viewport_updates": True})

import carb
import omni
import omni.kit.test
from isaacsim.core.api import PhysicsContext
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.wheeled_robots.robots import WheeledRobot

enable_extension("isaacsim.benchmark.services")
from benchmark_workloads.robots import check_robot_inventory
from isaacsim.benchmark.services import BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
from isaacsim.benchmark.services.validation_capture import collect_robot_endpoints
from isaacsim.benchmark.services.validation_report import (
    ValidationReport,
    require_validation_execution,
    run_validation,
)
from isaacsim.benchmark.services.workload_setup import viewport_products

# Create the benchmark
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_robots_evobot",
    workflow_metadata={
        "metadata": [
            {"name": "num_robots", "data": n_robot},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
)
robot_path = "/Isaac/Robots_Multiphysics/Fraunhofer/Evobot/evobot.usda"
scene_path = "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
benchmark.fully_load_stage(benchmark.assets_root_path + scene_path)
stage = omni.usd.get_context().get_stage()
PhysicsContext(physics_dt=1.0 / 60.0)
timeline = omni.timeline.get_timeline_interface()


def start_commands() -> None:
    """Start the robots rotating in place at the measurement boundary."""
    for robot in robots:
        robot.apply_wheel_actions(
            ArticulationAction(joint_positions=None, joint_efforts=None, joint_velocities=5 * np.array([1, -1]))
        )


def collect_validation(report: ValidationReport) -> None:
    """Record the end states of the current population without stepping.

    Args:
        report: Validation report.
    """
    collect_robot_endpoints(report, robots, population, wheel_targets=[5.0, -5.0])
    check_robot_inventory(report, stage, "/Robots", [f"/Robots/Robot_{i}" for i in range(population)])


exit_code = 1
results = []
try:
    for population_index, num_robot in enumerate(n_robot):
        # Metrics backends keep one result per phase name, so populations of equal size need distinct
        # names. The last population of each size keeps the plain name (the one dashboards have recorded);
        # earlier ones get their index.
        repeated = num_robot in n_robot[population_index + 1 :]
        suffix = f"_population_{population_index}" if repeated else ""
        benchmark.set_phase(
            f"loading_{num_robot}_robots{suffix}", start_recording_frametime=False, start_recording_runtime=True
        )

        robots = []
        positions = []
        for i in range(int(num_robot)):
            robot_prim_path = "/Robots/Robot_" + str(i)
            robot_usd_path = benchmark.assets_root_path + robot_path
            # position the robot
            MAX_IN_LINE = 10
            robot_position = np.array([-2 * (i % MAX_IN_LINE), -2 * np.floor(i / MAX_IN_LINE), 0])
            current_robot = WheeledRobot(
                prim_path=robot_prim_path,
                robot_path="head_link",
                wheel_dof_names=["left_wheel_joint", "right_wheel_joint"],
                create_robot=True,
                usd_path=robot_usd_path,
                position=robot_position,
            )
            stage.GetPrimAtPath(robot_prim_path).GetVariantSets().SetSelection("Physics", "physx")

            omni.kit.app.get_app().update()
            omni.kit.app.get_app().update()

            robots.append(current_robot)
            positions.append(robot_position)

        # Physics views without playback: robots cannot move until the fixed warmup.
        initialize_simulation()

        for robot, position in zip(robots, positions):
            robot.initialize()
            robot.set_default_state(position=position)
            robot.set_joints_default_state(
                positions=robot.get_joint_positions(),
                velocities=np.zeros(robot.num_dof),
                efforts=np.zeros(robot.num_dof),
            )
            # Hold the robots at rest through readiness and the fixed warmup.
            robot.post_reset()
            robot.apply_wheel_actions(ArticulationAction(joint_velocities=np.zeros(2)))

        omni.kit.app.get_app().update()
        omni.kit.app.get_app().update()

        # Perform benchmark
        benchmark.finish_loading(
            viewport_products(not headless),
            benchmark_phase=f"benchmark_{num_robot}_robots{suffix}",
            before_benchmark=start_commands,
        )

        for _ in range(1, n_frames):
            omni.kit.app.get_app().update()

        # Each population is validated before the next one replaces it. Populations of equal size end in
        # different states, so each population has its own reference.
        population = int(num_robot)
        try:
            results.append(
                run_validation(
                    benchmark,
                    {
                        "scene": scene_path,
                        "robot": robot_path,
                        "num_robots": population,
                        "num_frames": n_frames,
                        "population_index": population_index,
                    },
                    collect_validation,
                    phase=f"validation_{num_robot}_robots{suffix}",
                    part=f"population_{population_index}",
                )
            )
        except BaseException:
            # Keep the measured phases of every population.
            benchmark.stop()
            raise
        timeline.stop()

    benchmark.stop()
    for result in results:
        require_validation_execution(result)
    exit_code = 0
finally:
    timeline.stop()
    simulation_app.close(exit_code=exit_code)
