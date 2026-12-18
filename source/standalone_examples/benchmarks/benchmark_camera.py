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

"""Benchmark camera rendering performance in Isaac Sim."""

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--num-cameras", type=int, default=1, help="Number of cameras")
parser.add_argument(
    "--resolution", nargs=2, type=int, default=[1280, 720], help="Camera resolution as [width, height] px"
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
    "--tick-rate", type=float, default=0.0, help="Tick rate for camera sensors (Hz). 0.0 means default rate."
)

args, unknown = parser.parse_known_args()

n_camera = args.num_cameras
resolution = args.resolution
n_gpu = args.num_gpus
n_frames = args.num_frames
gpu_frametime = args.gpu_frametime
headless = args.non_headless
viewport_updates = args.viewport_updates
tick_rate = args.tick_rate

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
import omni.replicator.core as rep
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.benchmark.services")
from isaacsim.benchmark.services import DEFAULT_RECORDERS, BaseIsaacBenchmark
from isaacsim.benchmark.services.validation_capture import (
    CaptureSession,
    capture_images,
    check_products,
    describe_product,
)
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation

# Create the benchmark
# Define recorders to use, use default set, other combinations, or custom data recorders
recorders = DEFAULT_RECORDERS + ["gpu_frametime"] if gpu_frametime else DEFAULT_RECORDERS
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_camera",
    workflow_metadata={
        "metadata": [
            {"name": "num_cameras", "data": n_camera},
            {"name": "width", "data": resolution[0]},
            {"name": "height", "data": resolution[1]},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
    recorders=recorders,
)
benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

scene_path = "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
benchmark.fully_load_stage(benchmark.assets_root_path + scene_path)

omni.kit.app.get_app().update()

timeline = omni.timeline.get_timeline_interface()
cameras = []
for i in range(n_camera):
    cameras.append(
        rep.create.camera(
            name=f"cam_{i}",
            position=[-8, 13, 2.0],
            rotation=[90, 0, 90 + i * 360 / n_camera],
            tick_rate=tick_rate,
        )
    )
render_products = []
for i, cam in enumerate(cameras):
    render_products.append(rep.create.render_product(cam, (resolution[0], resolution[1]), name=f"rp_{i}"))

omni.kit.app.get_app().update()
cameras = rep.create.group(cameras)

# Evaluate the Replicator graph once during loading, as before the fixed-step start.
rep.orchestrator.preview()

stage = omni.usd.get_context().get_stage()
products = [describe_product(stage, product.path) for product in render_products]


def collect_validation(report: ValidationReport) -> None:
    """Capture the golden RGB and instance coverage of camera 0, and check every camera's frame.

    Args:
        report: Validation report.
    """
    check_products(report, stage, products)
    with CaptureSession(report) as session:
        # The camera count scales (up to 8 GPUs), so only camera 0, whose pose does not depend on the count,
        # has reference images; the other cameras are checked for a delivered, non-empty frame.
        capture_images(report, session, products, rgb=True, segmentation=True, reference_products=[0])


exit_code = 1
try:
    # Readiness runs paused; finish_loading plays the profile's fixed warmup, then starts measurement.
    benchmark.finish_loading([product.path for product in render_products])
    for _ in range(n_frames):
        omni.kit.app.get_app().update()
    finish_validation(
        benchmark,
        {
            "scene": scene_path,
            "num_cameras": n_camera,
            "num_frames": n_frames,
            "tick_rate": tick_rate,
            "products": products,
        },
        collect_validation,
    )
    exit_code = 0
finally:
    timeline.stop()
    simulation_app.close(exit_code=exit_code)
