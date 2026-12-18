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

"""Benchmark RTX lidar sensor performance in Isaac Sim."""

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--num-sensors", type=int, default=1, help="Number of sensors")
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument(
    "--lidar-type", type=str, default="Rotary", choices=["Rotary", "Solid_State"], help="Type of lidar to create"
)

parser.add_argument("--num-frames", type=int, default=600, help="Number of frames to run benchmark for")
parser.add_argument("--non-headless", action="store_false", help="Run with GUI - nonheadless mode")
parser.add_argument(
    "--debug-draw",
    action="store_true",
    help="Draw each lidar's point cloud (RtxLidarDebugDrawPointCloudBuffer); visible only with --non-headless",
)
parser.add_argument(
    "--backend-type",
    default="OmniPerfKPIFile",
    choices=["LocalLogMetrics", "JSONFileMetrics", "OsmoKPIFile", "OmniPerfKPIFile"],
    help="Benchmarking backend, defaults",
)


args, unknown = parser.parse_known_args()

n_sensor = args.num_sensors
n_gpu = args.num_gpus
n_frames = args.num_frames
headless = args.non_headless
debug_draw = args.debug_draw

from isaacsim import SimulationApp

# The viewport is not part of the lidar workload: it does not render when headless.
simulation_app = SimulationApp({"headless": headless, "max_gpu_count": n_gpu, "disable_viewport_updates": True})

import carb
import omni
import omni.replicator.core as rep
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.sensors.experimental.rtx import Lidar
from pxr import Gf

enable_extension("isaacsim.benchmark.services")
from isaacsim.benchmark.services import BaseIsaacBenchmark
from isaacsim.benchmark.services.validation_capture import (
    CaptureSession,
    capture_point_clouds,
    check_products,
    describe_product,
)
from isaacsim.benchmark.services.validation_report import ValidationReport, finish_validation
from isaacsim.benchmark.services.workload_setup import viewport_products

# Create the benchmark
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_rtx_lidar",
    workflow_metadata={
        "metadata": [
            {"name": "num_3d_lidars", "data": n_sensor},
            {"name": "lidar_type", "data": args.lidar_type},
            {"name": "debug_draw", "data": debug_draw},
            {
                "name": "lidar_consumer",
                "data": "RtxLidarDebugDrawPointCloudBuffer" if debug_draw else "GenericModelOutput",
            },
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
)
benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

scene_path = "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
benchmark.fully_load_stage(benchmark.assets_root_path + scene_path)
timeline = omni.timeline.get_timeline_interface()
hydra_textures = []
# Each lidar's scan consumer: the `GenericModelOutput` annotator, or with `--debug-draw` the debug-draw writer.
# A lidar product with no consumer produces no scan.
consumers = []
sensors = []
lidar_type = args.lidar_type
for i in range(n_sensor):
    lidar_path = "/World/Rtx" + lidar_type + "Lidar_" + str(i)
    sensor_translation = Gf.Vec3f([-8, 13 + i * 2.0, 2.0])  # these positions are used for full_warehouse.usd
    # make sure to test rotary and solid state together.
    lidar_config = "Example_" + lidar_type
    print("Lidar Config:", lidar_config)

    lidar = Lidar.create(
        path=lidar_path,
        config=lidar_config,
        translations=[sensor_translation[0], sensor_translation[1], sensor_translation[2]],
        orientations=[1.0, 0.0, 0.0, 0.0],  # wxyz
    )
    sensor = lidar.prims[0]
    sensors.append(sensor)

    hydra_texture = rep.create.render_product(sensor.GetPath(), [1, 1], name="Isaac")
    hydra_textures.append(hydra_texture)
    if debug_draw:
        # Accumulate full scans and draw them; the drawing is visible only in the viewport.
        consumer = rep.writers.get("RtxLidarDebugDrawPointCloudBuffer")
        consumer.initialize()
    else:
        # The sensor's scan output, which the deprecated `IsaacCreateRTXLidarScanBuffer` recommends in its place.
        consumer = rep.AnnotatorRegistry.get_annotator("GenericModelOutput")
    consumer.attach([hydra_texture])
    consumers.append(consumer)

    omni.kit.app.get_app().update()

stage = omni.usd.get_context().get_stage()
products = [describe_product(stage, texture.path) for texture in hydra_textures]


def collect_validation(report: ValidationReport) -> None:
    """Record the last scan each lidar completes at the measurement end.

    Args:
        report: Validation report.
    """
    check_products(report, stage, products)
    with CaptureSession(report) as session:
        capture_point_clouds(report, session, products)


exit_code = 1
try:
    # Lidar products are verified after the fixed warmup; finish_loading starts playback.
    benchmark.finish_loading([product["path"] for product in products] + viewport_products(not headless))
    for _ in range(1, n_frames):
        omni.kit.app.get_app().update()

    finish_validation(
        benchmark,
        {"scene": scene_path, "lidar_type": lidar_type, "num_frames": n_frames, "products": products},
        collect_validation,
    )
    exit_code = 0
finally:
    timeline.stop()

    for consumer in consumers:
        consumer.detach()
    omni.kit.app.get_app().update()

    for texture in hydra_textures:
        omni.kit.app.get_app().update()
        texture.destroy()
        texture = None
    omni.kit.app.get_app().update()

    simulation_app.close(exit_code=exit_code)
