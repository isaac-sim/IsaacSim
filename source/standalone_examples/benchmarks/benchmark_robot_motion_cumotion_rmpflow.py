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

"""Benchmark cuMotion RMPflow (Franka + WorldBinding + RmpFlowController) under timeline / physics steps."""

from __future__ import annotations

import argparse
import time
from collections.abc import Callable
from dataclasses import dataclass

parser = argparse.ArgumentParser()
parser.add_argument(
    "--num-frames", type=int, default=600, help="Number of app update frames to run in the benchmark phase"
)
parser.add_argument(
    "--backend-type",
    default="OmniPerfKPIFile",
    choices=["LocalLogMetrics", "JSONFileMetrics", "OsmoKPIFile", "OmniPerfKPIFile"],
    help="Benchmarking backend, defaults",
)
parser.add_argument("--non-headless", action="store_false", help="Run with GUI - nonheadless mode")
parser.add_argument(
    "--profile-python",
    action="store_true",
    help="Profile the measured loop with cProfile and print the top functions; adds overhead to every Python call",
)

args, unknown = parser.parse_known_args()

n_frames = args.num_frames
headless = args.non_headless
profile_python = args.profile_python

from isaacsim import SimulationApp

# The viewport is not part of the motion workload: it does not render when headless.
simulation_app = SimulationApp({"headless": headless, "disable_viewport_updates": True})  #  "max_gpu_count": n_gpus

import numpy as np
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.benchmark.services")
enable_extension("isaacsim.robot_motion.cumotion.examples")

import cProfile
import pstats

from benchmark_workloads.robots import (
    check_controller_steps,
    check_motion_targets,
    collect_tool_endpoint,
    measured_physics_steps,
    resolve_tool_attachment,
    robot_body_paths,
)
from isaacsim.benchmark.services import BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
from isaacsim.benchmark.services.metrics.measurements import SingleMeasurement
from isaacsim.benchmark.services.validation_capture import collect_articulation_endpoints
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import set_articulation_defaults, viewport_products
from isaacsim.core.experimental.prims import Articulation
from isaacsim.robot_motion.cumotion.examples.rmp_flow.scenario import FrankaRmpFlowExample

profiler = cProfile.Profile() if profile_python else None

benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_robot_motion_cumotion_rmpflow",
    workflow_metadata={
        "metadata": [
            {"name": "num_frames", "data": n_frames},
            {"name": "profile_python", "data": profile_python},
        ]
    },
    backend_type=args.backend_type,
)


@dataclass
class _PhysicsStepTimingRecorder:
    """Fixed-size buffer + index: O(1) per physics callback, no list growth."""

    buffer: np.ndarray
    idx: int = 0
    enabled: bool = False


def _make_physics_pre_step(
    scenario: FrankaRmpFlowExample, recorder: _PhysicsStepTimingRecorder
) -> Callable[[float, object], None]:
    """Build callback for SimulationManager.register_callback(PHYSICS_PRE_STEP).

    Args:
        scenario: cuMotion scenario to update before each physics step.
        recorder: Timing buffer in which to store measured scenario-update durations.

    Returns:
        Physics pre-step callback that updates the scenario and records its duration.
    """

    def on_physics_pre_step(step_dt: float, context: object) -> None:
        if scenario._articulation is not None and not scenario._articulation.is_physics_tensor_entity_valid():
            return
        t0 = time.perf_counter()
        scenario.update(step_dt)
        if recorder.enabled and recorder.idx < recorder.buffer.shape[0]:
            recorder.buffer[recorder.idx] = (time.perf_counter() - t0) * 1000.0
            recorder.idx += 1

    return on_physics_pre_step


def _store_physics_step_timing_custom_measurements(phase_name: str, samples: np.ndarray) -> None:
    """Emit SingleMeasurement rows so the Summary Report includes them (DictMeasurement is not rendered).

    Args:
        phase_name: Benchmark phase to associate with the measurements.
        samples: Scenario-update durations in milliseconds.
    """
    prefix = "physics_pre_step scenario_update"
    if samples.size == 0:
        benchmark.store_custom_measurement(
            phase_name,
            SingleMeasurement(name=f"{prefix} samples", value=0, unit=""),
        )
        return
    benchmark.store_custom_measurement(
        phase_name,
        SingleMeasurement(name=f"{prefix} samples", value=int(samples.size), unit=""),
    )
    benchmark.store_custom_measurement(
        phase_name,
        SingleMeasurement(name=f"{prefix} mean", value=float(np.mean(samples)), unit="ms"),
    )
    benchmark.store_custom_measurement(
        phase_name,
        SingleMeasurement(name=f"{prefix} p95", value=float(np.percentile(samples, 95)), unit="ms"),
    )
    benchmark.store_custom_measurement(
        phase_name,
        SingleMeasurement(name=f"{prefix} max", value=float(np.max(samples)), unit="ms"),
    )


physics_timing = _PhysicsStepTimingRecorder(buffer=np.empty(n_frames, dtype=np.float64))

print("Loading phase...")
benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

scenario = FrankaRmpFlowExample()
simulation_app.run_coroutine(scenario.load())

simulation_app.update()

timeline = omni.timeline.get_timeline_interface()
# Scenario setup can leave the timeline playing after a fixed number of updates.
if timeline.is_playing():
    timeline.pause()
    timeline.commit()
# Physics views without playback: the controller starts at the measurement boundary.
initialize_simulation()
robot = Articulation("/panda", reset_xform_op_properties=False)
lower, upper = (value.numpy() for value in robot.get_dof_limits())
robot.set_dof_positions(np.clip(robot.get_dof_positions().numpy(), lower, upper))
initial_joints = robot.get_dof_positions().numpy().copy()
set_articulation_defaults(robot, robot.get_world_poses()[0].numpy().copy())
# Hold the arm and reset the controller history through readiness and the fixed warmup.
robot.reset_to_default_state(warn_on_non_default_state=True)
robot.set_dof_position_targets(initial_joints)
robot.set_dof_velocity_targets(0.0)
scenario._sim_time = 0.0
scenario._world_binding.get_world_interface().update_world_to_robot_root_transforms(robot.get_world_poses())
scenario._world_binding.synchronize_transforms()
estimated = scenario._robot_spec.joint_state(positions=robot.get_dof_positions(), as_robot_state=True)
scenario._controller_reset = scenario._controller.reset(estimated_state=estimated, t=0.0)
if not scenario._controller_reset:
    raise RuntimeError("cuMotion controller reset did not complete")
physics_callback_id = None


def start_commands() -> None:
    """Begin controller execution, and profiling when enabled, on the first measured physics step."""
    global physics_callback_id
    physics_callback_id = SimulationManager.register_callback(
        _make_physics_pre_step(scenario, physics_timing),
        event=SimulationEvent.PHYSICS_PRE_STEP,
        order=0,
    )
    if profiler is not None:
        profiler.enable()


try:
    benchmark.finish_loading(viewport_products(not headless), before_benchmark=start_commands)
except Exception:
    simulation_app.close(exit_code=1)
    raise
print("Benchmark phase...")
physics_timing.idx = 0
physics_timing.enabled = True
for _ in range(n_frames):
    simulation_app.update()
physics_timing.enabled = False

benchmark.store_measurements()

samples = physics_timing.buffer[: physics_timing.idx]
_store_physics_step_timing_custom_measurements("benchmark", samples)
if physics_timing.idx != n_frames:
    print(
        f"Warning: expected {n_frames} physics pre-step samples, recorded {physics_timing.idx} "
        "(check articulation validity / physics substeps)."
    )
if samples.size:
    print(
        "physics_pre_step scenario_update (ms): mean="
        f"{float(np.mean(samples)):.4f} p95={float(np.percentile(samples, 95)):.4f} "
        f"max={float(np.max(samples)):.4f} (n={samples.size})"
    )
else:
    print("physics_pre_step scenario_update: no samples recorded")

if profiler is not None:
    profiler.disable()


def collect_validation(report: ValidationReport) -> None:
    """Record the arm end state, the controller step count, and the tool error to the target.

    Args:
        report: Validation report.
    """
    collect_articulation_endpoints(report, robot, 1)
    check_motion_targets(report, robot)
    check_controller_steps(report, physics_timing.idx, measured_physics_steps(benchmark))
    stage = omni.usd.get_context().get_stage()
    attachment = resolve_tool_attachment(
        scenario._controller._cumotion_robot.directory / "robot.urdf",
        scenario._tool_frame,
        robot_body_paths(stage, "/panda"),
    )
    target_position, target_orientation = (value.numpy()[0] for value in scenario._target.get_world_poses())
    collect_tool_endpoint(report, attachment, target_position, target_orientation)


validation_error = None
try:
    finish_validation(benchmark, {"num_frames": n_frames}, collect_validation)
except Exception as error:  # noqa: BLE001
    # finish_validation has written the metrics; any failure must fail the process.
    validation_error = error

print("Stopping benchmark...")
SimulationManager.deregister_callback(physics_callback_id)

for i in range(10):
    simulation_app.update()
print("Stopping timeline...")
timeline.stop()
for i in range(10):
    simulation_app.update()

print("Closing simulation app...")

if profiler is not None:
    # print out the stats according to longest `tottime` and `cumtime`:
    print("*" * 100)
    print("cumulative time:")
    stats = pstats.Stats(profiler)
    stats.sort_stats("cumtime").print_stats(10)
    print("*" * 100)
    print("total time:")
    stats.sort_stats("tottime").print_stats(10)
    print("*" * 100)

if validation_error is not None:
    print(validation_error)
simulation_app.close(exit_code=int(validation_error is not None))
print("Benchmark completed")
