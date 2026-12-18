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

"""Benchmark RTX radar sensor performance in Isaac Sim."""

import argparse
from typing import Any

parser = argparse.ArgumentParser()
parser.add_argument("--num-sensors", type=int, default=1, help="Number of sensors")
parser.add_argument("--num-frames", type=int, default=600, help="Number of frames to run benchmark for")
parser.add_argument("--num-gpus", type=int, default=None, help="Number of GPUs on machine.")
parser.add_argument("--non-headless", action="store_false", help="Run with GUI - nonheadless mode")
parser.add_argument(
    "--debug-draw",
    action="store_true",
    help="Draw each radar's point cloud (RtxRadarDebugDrawPointCloud); visible only with --non-headless",
)
parser.add_argument(
    "--backend-type",
    default="OmniPerfKPIFile",
    choices=["LocalLogMetrics", "JSONFileMetrics", "OsmoKPIFile", "OmniPerfKPIFile"],
    help="Benchmarking backend, defaults",
)
parser.add_argument(
    "--tick-rate", type=float, default=0.0, help="Tick rate for radar sensors (Hz). 0.0 means default rate."
)

args, unknown = parser.parse_known_args()

n_sensor = args.num_sensors
n_frames = args.num_frames
n_gpus = args.num_gpus
tick_rate = args.tick_rate
headless = args.non_headless
debug_draw = args.debug_draw

from isaacsim import SimulationApp

# The viewport is not part of the radar workload: it does not render when headless.
simulation_app = SimulationApp(
    {"headless": headless, "enable_motion_bvh": True, "max_gpu_count": n_gpus, "disable_viewport_updates": True}
)

import carb
import omni.kit.test
import omni.replicator.core as rep
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.sensors.experimental.rtx import Radar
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


# Create RTX Radar from params
def add_rtx_radar(prim_path: str, sensor_translation: Any, sensor_orientation: Any) -> Any:
    """Create an RTX radar sensor at the specified path and transform.

    Args:
        prim_path: Stage path at which to create the radar prim.
        sensor_translation: Radar position in stage coordinates.
        sensor_orientation: Radar orientation as a scalar-first quaternion.

    Returns:
        Created radar sensor prim.
    """
    radar = Radar.create(
        path=prim_path,
        translations=[
            sensor_translation[0],
            sensor_translation[1],
            sensor_translation[2],
        ],
        orientations=[
            sensor_orientation.GetReal(),
            sensor_orientation.GetImaginary()[0],
            sensor_orientation.GetImaginary()[1],
            sensor_orientation.GetImaginary()[2],
        ],
    )
    return radar.prims[0]


# ----------------------------------------------------------------------
# Create benchmark
benchmark = BaseIsaacBenchmark(
    benchmark_name="benchmark_rtx_radar",
    workflow_metadata={
        "metadata": [
            {"name": "num_radars", "data": n_sensor},
            {"name": "debug_draw", "data": debug_draw},
            {"name": "num_gpus", "data": carb.settings.get_settings().get("/renderer/multiGpu/currentGpuCount")},
        ]
    },
    backend_type=args.backend_type,
)
benchmark.set_phase("loading", start_recording_frametime=False, start_recording_runtime=True)

scene_path = "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
benchmark.fully_load_stage(benchmark.assets_root_path + scene_path)
timeline = omni.timeline.get_timeline_interface()
sensors = []
# Each radar's point-cloud consumer: the debug-draw writer, or the extraction annotator it is built on.
consumers = []
hydra_textures = []

for i in range(n_sensor):
    radar_path = f"/World/rtx_radar_{i}"
    sensor_translation = Gf.Vec3f([-0.937, -2.0 + i * 2.0, 0.8940])  # defined for full_warehouse.usd
    sensor_orientation = Gf.Quatd(0.70711, 0.70711, 0, 0)
    sensor = add_rtx_radar(radar_path, sensor_translation, sensor_orientation)
    if sensor is None:
        carb.log_error(f"Failed to create RTX radar at {radar_path}. Ensure Motion BVH is enabled.")
        continue
    if tick_rate > 0:
        sensor.GetAttribute("omni:sensor:tickRate").Set(tick_rate)
    sensors.append(sensor)

    hydra = rep.create.render_product(sensor.GetPath(), [1, 1], name="Isaac")
    hydra_textures.append(hydra)

    if debug_draw:
        # Extract each radar's point cloud and draw it; the drawing is visible only in the viewport.
        consumer = rep.writers.get("RtxRadarDebugDrawPointCloud")
        consumer.initialize()
    else:
        # The same point-cloud extraction without the drawing. A radar product with no consumer produces no scan.
        consumer = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloudNoAccumulator")
    consumer.attach([hydra])
    consumers.append(consumer)

    omni.kit.app.get_app().update()

stage = omni.usd.get_context().get_stage()
products = [describe_product(stage, texture.path) for texture in hydra_textures]


def collect_validation(report: ValidationReport) -> None:
    """Record the detections each radar produced by the measurement end: counts and ranges only.

    Args:
        report: Validation report.
    """
    check_products(report, stage, products)
    with CaptureSession(report) as session:
        capture_point_clouds(report, session, products)


exit_code = 1
try:
    # Radar products are verified after the fixed warmup; finish_loading starts playback.
    benchmark.finish_loading([product["path"] for product in products] + viewport_products(not headless))

    # NOTE: Need extra updates to process full num of frames
    omni.kit.app.get_app().update()
    omni.kit.app.get_app().update()

    for _ in range(0, n_frames):
        omni.kit.app.get_app().update()

    finish_validation(
        benchmark,
        {
            "scene": scene_path,
            "num_sensors": n_sensor,
            "num_frames": n_frames,
            "tick_rate": tick_rate,
            "products": products,
        },
        collect_validation,
    )
    exit_code = 0
finally:
    timeline.stop()

    # Destroy sensor components

    for consumer in consumers:
        consumer.detach()
    omni.kit.app.get_app().update()

    for texture in hydra_textures:
        omni.kit.app.get_app().update()
        texture.destroy()
        texture = None
    omni.kit.app.get_app().update()

    simulation_app.close(exit_code=exit_code)
