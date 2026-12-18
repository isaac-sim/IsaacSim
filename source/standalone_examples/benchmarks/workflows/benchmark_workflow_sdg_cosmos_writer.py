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

"""Workflow benchmark: synthetic data capture with Replicator ``CosmosWriter``."""

import argparse
import os
import shutil
import sys
import tempfile
from pathlib import Path

# Sibling package of the benchmark scripts: benchmarks/benchmark_workloads.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

parser = argparse.ArgumentParser()
parser.add_argument("--num-frames", type=int, default=60, help="Frames to capture")
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument("--resolution", nargs=2, type=int, default=[1280, 720], help="Render product resolution")
parser.add_argument("--gpu-frametime", action="store_true", help="Enable GPU frametime measurement")
parser.add_argument("--non-headless", action="store_true", help="Run with GUI")
parser.add_argument(
    "--viewport-updates",
    dest="disable_viewport_updates",
    action="store_false",
    default=True,
    help="Enable viewport updates when headless",
)
parser.add_argument(
    "--backend-type",
    default="OmniPerfKPIFile",
    choices=["LocalLogMetrics", "JSONFileMetrics", "OsmoKPIFile", "OmniPerfKPIFile"],
    help="Benchmarking backend",
)
parser.add_argument(
    "--output-dir",
    default=None,
    help="CosmosWriter disk backend output directory (default: a new temporary directory for each run)",
)
parser.add_argument("--delete-data-when-done", action="store_true", help="Remove output directory after benchmark")

args, unknown = parser.parse_known_args()

num_frames = args.num_frames
width, height = args.resolution[0], args.resolution[1]
n_gpu = args.num_gpus
gpu_frametime = args.gpu_frametime
headless = not args.non_headless
disable_viewport_updates = args.disable_viewport_updates

from isaacsim import SimulationApp

simulation_app = SimulationApp(
    {"headless": headless, "max_gpu_count": n_gpu, "disable_viewport_updates": disable_viewport_updates}
)

import carb
import omni.kit.app
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.benchmark.services")
from benchmark_workloads.sdg import check_body_motion, check_cosmos_dataset, read_body_positions
from isaacsim.benchmark.services import DEFAULT_RECORDERS, BaseIsaacBenchmark
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import viewport_products
from isaacsim.core.experimental.prims import RigidPrim

recorders = list(DEFAULT_RECORDERS) + (["gpu_frametime"] if gpu_frametime else [])
# A new, empty folder per run by default, so files of an earlier run cannot stand in for missed writes or break
# the exact frame-set check. A folder given with --output-dir is never cleared before writing; pass an empty one.
out_dir = args.output_dir or tempfile.mkdtemp(prefix="isaac_workflow_cosmos_writer_")
os.makedirs(out_dir, exist_ok=True)

benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_workflow_sdg_cosmos_writer",
    workflow_metadata={
        "metadata": [
            {"name": "num_frames", "data": num_frames},
            {"name": "width", "data": width},
            {"name": "height", "data": height},
            {"name": "output_dir", "data": out_dir},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
    recorders=recorders,
)

benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

carb.settings.get_settings().set("rtx/post/dlss/execMode", 2)
carb.settings.get_settings().set_bool("/app/omni.graph.scriptnode/opt_in", True)

rep.orchestrator.set_capture_on_play(False)
rep.settings.set_stage_up_axis("Z")
rep.settings.set_stage_meters_per_unit(1.0)

omni.usd.get_context().new_stage()
rep.functional.create.dome_light(intensity=500)

plane = rep.functional.create.plane(position=(0, 0, 0), scale=(10, 10, 1), semantics={"class": "plane"})
rep.functional.physics.apply_collider(plane)

sphere = rep.functional.create.sphere(position=(0, 0, 3), semantics={"class": "sphere"})
rep.functional.physics.apply_collider(sphere)
rep.functional.physics.apply_rigid_body(sphere)

cube = rep.functional.create.cube(position=(1, 1, 2), scale=0.5, semantics={"class": "cube"})
rep.functional.physics.apply_collider(cube)
rep.functional.physics.apply_rigid_body(cube)

camera = rep.functional.create.camera(position=(5, 5, 3), look_at=(0, 0, 0))
rp = rep.create.render_product(camera, (width, height))

segmentation_mapping = {
    "plane": [0, 0, 255, 255],
    "cube": [255, 0, 0, 255],
    "sphere": [0, 255, 0, 255],
}
backend = rep.backends.get("DiskBackend")
backend.initialize(output_dir=out_dir)
cosmos_writer = rep.WriterRegistry.get("CosmosWriter")
cosmos_writer.initialize(backend=backend, segmentation_mapping=segmentation_mapping)
cosmos_writer.attach(rp)

timeline = omni.timeline.get_timeline_interface()
# Physics views without playback: the bodies stay at their initial poses until measurement.
initialize_simulation()
bodies = RigidPrim([str(sphere.GetPath()), str(cube.GetPath())])
bodies.set_default_state(
    positions=[[0, 0, 3], [1, 1, 2]],
    orientations=[[1, 0, 0, 0], [1, 0, 0, 0]],
    linear_velocities=[[0, 0, 0], [0, 0, 0]],
    angular_velocities=[[0, 0, 0], [0, 0, 0]],
)
bodies.reset_to_default_state(warn_on_non_default_state=True)


def collect_validation(report: ValidationReport) -> None:
    """Check that the bodies fell during measurement, then the written Cosmos dataset.

    Args:
        report: Validation report.
    """
    positions, rendered = read_body_positions(bodies)
    check_body_motion(report, positions, [[0, 0, 3], [1, 1, 2]], rendered)
    timeline.pause()
    rep.orchestrator.wait_until_complete()
    cosmos_writer.detach()
    check_cosmos_dataset(report, out_dir, num_frames, segmentation_mapping)


exit_code = 1
try:
    # The profile declares no warmup updates: measurement starts with the bodies at rest.
    benchmark.finish_loading([rp.path] + viewport_products(not (headless and disable_viewport_updates)))

    for _ in range(num_frames):
        omni.kit.app.get_app().update()
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)

    finish_validation(benchmark, {"num_frames": num_frames, "resolution": [width, height]}, collect_validation)
    exit_code = 0
finally:
    rp.destroy()
    if args.delete_data_when_done and os.path.isdir(out_dir):
        shutil.rmtree(out_dir, ignore_errors=True)

    simulation_app.close(exit_code=exit_code)
