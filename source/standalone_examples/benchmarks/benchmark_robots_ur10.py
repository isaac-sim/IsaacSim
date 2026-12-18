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

"""Benchmark UR10 robot articulation simulation performance."""

import argparse
from collections.abc import Callable
from typing import Any

parser = argparse.ArgumentParser()
parser.add_argument("--num-robots", type=int, default=1, help="Number of robots")
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument("--num-frames", type=int, default=600, help="Number of frames to run benchmark for")
parser.add_argument("--device", type=str, default="cpu", help="simulation device, cpu or cuda")
parser.add_argument("--visual", type=bool, default=False, help="Render for debugging purposes")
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
device = args.device
visual = args.visual

import numpy as np
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": not visual, "max_gpu_count": n_gpu})

from functools import partial

import carb
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.physics.core
import omni.timeline
from isaacsim.core.api import PhysicsContext, World
from isaacsim.core.deprecation_manager import import_module
from isaacsim.core.experimental.prims import Articulation, XformPrim
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.storage.native import get_assets_root_path
from omni.kit.viewport.utility import get_active_viewport

enable_extension("isaacsim.benchmark.services")
from benchmark_workloads.robots import check_controller_steps, check_robot_inventory, measured_physics_steps
from isaacsim.benchmark.services import BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
from isaacsim.benchmark.services.validation_capture import collect_articulation_endpoints
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import set_articulation_defaults, viewport_products

torch = import_module("torch")

# Create the benchmark
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_robots_ur10",
    workflow_metadata={
        "metadata": [
            {"name": "num_robots", "data": n_robot},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
            {"name": "device", "data": device},
        ]
    },
    backend_type=args.backend_type,
)

# Something about this being in an array makes it work as a global variable inside the physics sub
timestep = [0]
# Number of physics steps on which the controller set new targets.
controller_steps = [0]

# v_max is the maximum velocity that each joint will hit in its range of motion
v_max = torch.tensor([2.09, 2.09, 3.14, 3.14, 3.14, 3.14])

# T is the period of each sinusoid
T = torch.tensor([9.43, 9.43, 6.28, 6.28, 6.28, 6.28])

joint_indices = torch.arange(6)

robot_path = "/ur10"


def get_clipped_joint_ranges(articulation_view: Any) -> tuple[Any, Any]:
    """Compute joint ranges clipped to a 2-pi window for the given articulation.

    Args:
        articulation_view: UR10 articulation view from which to read degree-of-freedom limits.

    Returns:
        Lower and upper joint-limit tensors, with ranges wider than one revolution clipped around their midpoint.
    """
    lower_limit, upper_limit = articulation_view.get_dof_limits()
    # convert to numpy
    lower_limit = torch.from_numpy(lower_limit.numpy())
    upper_limit = torch.from_numpy(upper_limit.numpy())

    l = lower_limit.clone()
    u = upper_limit.clone()
    d = upper_limit - lower_limit
    mask = d > 2 * torch.pi

    if torch.any(mask):
        l[mask] = (upper_limit[mask] - lower_limit[mask]) / 2 + lower_limit[mask] - torch.pi
        u[mask] = (upper_limit[mask] - lower_limit[mask]) / 2 + lower_limit[mask] + torch.pi

    return l, u


def get_joint_commands(
    articulation_view: Any, v_max: Any, T: Any, joint_indices: Any
) -> tuple[Callable[[float], Any], Callable[[float], Any]]:
    """Generate sinusoidal position and velocity command functions for the joints.

    Args:
        articulation_view: UR10 articulation view whose limits bound the position commands.
        v_max: Peak velocity for each commanded joint in radians per second. Reduced where the resulting
            amplitude would exceed half the clipped joint range.
        T: Full period of the sinusoidal trajectory in seconds.
        joint_indices: Degree-of-freedom indices to command.

    Returns:
        Position and velocity functions that evaluate the bounded sinusoidal trajectory at a given time.
    """
    lower_joint_limits, upper_joint_limits = get_clipped_joint_ranges(articulation_view)

    # Convert joint_indices to numpy if it's a torch tensor
    joint_indices_np = joint_indices.cpu().numpy() if torch.is_tensor(joint_indices) else joint_indices

    lower_joint_limits = lower_joint_limits[:, joint_indices_np]
    upper_joint_limits = upper_joint_limits[:, joint_indices_np]

    p_0 = lower_joint_limits + (upper_joint_limits - lower_joint_limits) / 2
    omega = 2 * torch.pi / T
    amplitude = torch.minimum((upper_joint_limits - lower_joint_limits) / 2, v_max / omega)

    position = lambda t: p_0 - amplitude * torch.cos(omega * t)
    velocity = lambda t: amplitude * omega * torch.sin(omega * t)

    return position, velocity


def on_physics_step(
    articulation_view: Any,
    position_commands: Callable[[float], Any] | None,
    velocity_commands: Callable[[float], Any],
    step: float,
    context: object,
) -> None:
    """Apply joint position and velocity commands on each physics step.

    Args:
        articulation_view: UR10 articulation view to command.
        position_commands: Function that evaluates desired joint positions for elapsed time, or ``None`` to skip.
        velocity_commands: Function that evaluates desired joint velocities for elapsed time.
        step: Duration of the current physics step in seconds.
        context: Physics callback context. This callback does not use it.
    """
    if position_commands is None:
        return
    # The sinusoid is periodic and bounded, so the controller drives the arms for the whole measured phase.
    timestep[0] += step

    dof_indices_np = joint_indices.cpu().numpy() if torch.is_tensor(joint_indices) else joint_indices

    position_command = position_commands(timestep[0])
    velocity_command = velocity_commands(timestep[0])

    position_command_np = position_command.cpu().numpy() if torch.is_tensor(position_command) else position_command
    velocity_command_np = velocity_command.cpu().numpy() if torch.is_tensor(velocity_command) else velocity_command

    controller_steps[0] += 1

    articulation_view.set_dof_position_targets(positions=position_command_np, dof_indices=dof_indices_np)
    articulation_view.set_dof_velocity_targets(velocities=velocity_command_np, dof_indices=dof_indices_np)


benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

get_active_viewport().updates_enabled = visual

robot_usd_path = get_assets_root_path() + "/Isaac/Robots_Multiphysics/UniversalRobots/ur10/ur10.usda"

my_world = World(backend="torch", device=device)
PhysicsContext(physics_dt=1.0 / 60.0)
MAX_IN_LINE = 10
positions = np.zeros((n_robot, 3))
robot_prim_paths = []
for i in range(n_robot):
    robot_prim_path = "/Robots/Robot_" + str(i)
    robot_prim_paths.append(robot_prim_path)
    # position the robot
    robot_position = np.array([-2 * (i % MAX_IN_LINE), -2 * np.floor(i / MAX_IN_LINE), 0])
    positions[i, :] = robot_position
    stage_utils.add_reference_to_stage(robot_usd_path, path=robot_prim_path)


omni.kit.app.get_app().update()
my_world.scene.add_default_ground_plane(z_position=-1)

# Articulation resolves to the root joint prim, so place the robot prims directly.
XformPrim(robot_prim_paths, positions=positions, reset_xform_op_properties=True)
robot_view = Articulation(robot_prim_paths)

timeline = omni.timeline.get_timeline_interface()
# Physics views without playback: the arms cannot move until the fixed warmup.
initialize_simulation()

position_commands, velocity_commands = get_joint_commands(robot_view, v_max, T, joint_indices)
physics_subscription = None

position_command = position_commands(0)
velocity_command = velocity_commands(0)

position_command_np = position_command.cpu().numpy() if torch.is_tensor(position_command) else position_command
velocity_command_np = velocity_command.cpu().numpy() if torch.is_tensor(velocity_command) else velocity_command
dof_indices_np = joint_indices.cpu().numpy() if torch.is_tensor(joint_indices) else joint_indices

robot_view.set_dof_positions(positions=position_command_np, dof_indices=dof_indices_np)
set_articulation_defaults(robot_view, positions)
# Hold the start of the sinusoid through readiness and the fixed warmup.
robot_view.reset_to_default_state(warn_on_non_default_state=True)
robot_view.set_dof_position_targets(positions=position_command_np, dof_indices=dof_indices_np)
robot_view.set_dof_velocity_targets(velocities=0.0, dof_indices=dof_indices_np)

omni.kit.app.get_app().update()
omni.kit.app.get_app().update()


def start_commands() -> None:
    """Begin the sinusoid controller on the first measured physics step."""
    global physics_subscription
    robot_view.set_dof_velocity_targets(velocities=velocity_command_np, dof_indices=dof_indices_np)
    physics_subscription = omni.physics.core.get_physics_simulation_interface().subscribe_physics_on_step_events(
        pre_step=False, order=0, on_update=partial(on_physics_step, robot_view, position_commands, velocity_commands)
    )


def collect_validation(report: ValidationReport) -> None:
    """Record the arm end states and check that the controller ran on every measured physics step.

    Args:
        report: Validation report.
    """
    collect_articulation_endpoints(report, robot_view, n_robot)
    check_controller_steps(report, controller_steps[0], measured_physics_steps(benchmark))
    check_robot_inventory(report, omni.usd.get_context().get_stage(), "/Robots", robot_prim_paths)


exit_code = 1
try:
    benchmark.finish_loading(viewport_products(visual), before_benchmark=start_commands)

    for _ in range(0, n_frames):
        omni.kit.app.get_app().update()

    finish_validation(
        benchmark,
        {
            "robot": "/Isaac/Robots_Multiphysics/UniversalRobots/ur10/ur10.usda",
            "num_robots": n_robot,
            "num_frames": n_frames,
            "device": device,
        },
        collect_validation,
    )
    exit_code = 0
finally:
    physics_subscription = None

    timeline.stop()
    simulation_app.close(exit_code=exit_code)
