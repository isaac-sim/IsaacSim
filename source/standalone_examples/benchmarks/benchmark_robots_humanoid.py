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

"""Benchmark humanoid robot simulation performance."""

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--num-robots", type=int, default=1, help="Number of robots")
parser.add_argument("--num-frames", type=int, default=600, help="Number of frames to run benchmark for")
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument("--max-in-line", type=int, default=10, help="Max number of robots in line")
parser.add_argument(
    "--physics",
    type=str,
    default="torch",
    choices=["warp", "torch", "numpy"],
    help="Choose physics backend - numpy for CPU",
)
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

n_robots = args.num_robots
n_frames = args.num_frames
n_gpus = args.num_gpus
max_line = args.max_in_line
physics_backend = args.physics
gpu_frametime = args.gpu_frametime
headless = args.non_headless
viewport_updates = args.viewport_updates

from isaacsim import SimulationApp

simulation_app = SimulationApp(
    {"headless": headless, "max_gpu_count": n_gpus, "disable_viewport_updates": viewport_updates}
)

import carb
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.kit.test
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.viewports import set_camera_view
from omni.kit.viewport.utility import get_active_viewport

enable_extension("isaacsim.benchmark.services")
from benchmark_workloads.robots import check_robot_inventory, record_joint_limits
from isaacsim.benchmark.services import DEFAULT_RECORDERS, BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
from isaacsim.benchmark.services.validation_capture import collect_articulation_endpoints
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import set_articulation_defaults, viewport_products

# Create benchmark
# Define recorders to use, use default set, other combinations, or custom data recorders
recorders = DEFAULT_RECORDERS + ["gpu_frametime"] if gpu_frametime else DEFAULT_RECORDERS
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_robots_humanoid",
    workflow_metadata={
        "metadata": [
            {"name": "num_robots", "data": n_robots},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
            {"name": "physics_backend", "data": physics_backend},
        ]
    },
    backend_type=args.backend_type,
    recorders=recorders,
)
benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

robot_path = benchmark.assets_root_path + "/Isaac/Robots_Multiphysics/Unitree/H1/h1.usda"
scene_path = benchmark.assets_root_path + "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
benchmark.fully_load_stage(scene_path)

SimulationManager.set_backend(physics_backend)
if physics_backend == "numpy":
    SimulationManager.set_physics_sim_device("cpu")
else:
    SimulationManager.set_physics_sim_device("cuda")

set_camera_view(eye=[-6, -15.5, 6.5], target=[-6, 10.5, -1], camera_prim_path="/OmniverseKit_Persp")

# Configure robots
robot_positions = []
for i in range(n_robots):
    prim_path = f"/Robots/Robot_{i}"
    stage_utils.add_reference_to_stage(robot_path, path=prim_path)
    # Position robots in a grid pattern:
    robot_positions.append([-3 * (i % max_line) + 3, -3 * (i // max_line), 1.05])

# Collect all robot prims into Articulation wrapper
robot_prim_paths = f"/Robots/Robot_.*"
robots = Articulation(robot_prim_paths, positions=robot_positions)

viewport = get_active_viewport()
viewport.set_texture_resolution([1280, 720])
omni.kit.app.get_app().update()
omni.kit.app.get_app().update()

# Start basic robot movement - elbow rotation
joint_name = "left_elbow"
dof_index = robots.get_dof_indices(joint_name)

stiffness_values = np.zeros((n_robots, 1), dtype=np.float32)
damping_values = np.zeros((n_robots, 1), dtype=np.float32)

# Set stiffness and damping
for robot_idx in range(n_robots):
    stiffness_values[robot_idx, 0] = 1.0
    damping_values[robot_idx, 0] = 1.0

robots.set_dof_gains(stiffnesses=stiffness_values, dampings=damping_values, dof_indices=dof_index)

ELBOW_JOINT_LIMITS = [-71, 149]  # degrees
target_positions_limit0_rad = np.full((n_robots, 1), np.deg2rad(ELBOW_JOINT_LIMITS[0]), dtype=np.float32)
target_positions_limit1_rad = np.full((n_robots, 1), np.deg2rad(ELBOW_JOINT_LIMITS[1]), dtype=np.float32)

timeline = omni.timeline.get_timeline_interface()
# Physics views without playback: the floating bases cannot move until the fixed warmup.
initialize_simulation()
set_articulation_defaults(robots, robot_positions)
# Hold the initial joint positions through readiness and the fixed warmup.
robots.reset_to_default_state(warn_on_non_default_state=True)
robots.set_dof_position_targets(positions=robots.get_dof_positions())


def collect_validation(report: ValidationReport) -> None:
    """Record the robot end states and how far joints ended beyond their limits.

    Args:
        report: Validation report.
    """
    collect_articulation_endpoints(report, robots, n_robots)
    record_joint_limits(
        report, robots.get_dof_positions().numpy(), *(value.numpy() for value in robots.get_dof_limits())
    )
    check_robot_inventory(
        report, omni.usd.get_context().get_stage(), "/Robots", [f"/Robots/Robot_{i}" for i in range(n_robots)]
    )


exit_code = 1
try:
    benchmark.finish_loading(viewport_products(not (headless and viewport_updates)))
    robots.set_dof_position_targets(positions=target_positions_limit0_rad, dof_indices=dof_index)
    # Move elbow joint between limits  - switch every 100 frames
    for i in range(0, n_frames):
        if (i // 100) % 2 == 0:
            robots.set_dof_position_targets(positions=target_positions_limit0_rad, dof_indices=dof_index)
        else:
            robots.set_dof_position_targets(positions=target_positions_limit1_rad, dof_indices=dof_index)
        omni.kit.app.get_app().update()

    finish_validation(
        benchmark,
        {
            "scene": scene_path.removeprefix(benchmark.assets_root_path),
            "robot": robot_path.removeprefix(benchmark.assets_root_path),
            "num_robots": n_robots,
            "num_frames": n_frames,
            "max_in_line": max_line,
            "physics_backend": physics_backend,
        },
        collect_validation,
    )
    exit_code = 0
finally:
    timeline.stop()
    simulation_app.close(exit_code=exit_code)
