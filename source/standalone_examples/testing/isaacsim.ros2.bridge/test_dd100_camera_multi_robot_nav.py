# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Smoke-test loading and stepping the three-robot DD100 hospital scene.

This test checks scene bindings, not camera delivery or Nav2 goal execution.
"""

import sys

from isaacsim import SimulationApp

# Default environment: Hospital

ENV_USD_PATH = "/Isaac/Samples/ROS2/Scenario/multiple_robot_dd100_hospital_navigation.usda"

CONFIG = {"renderer": "RealTimePathTracing", "headless": False}

# Example ROS2 bridge sample demonstrating the manual loading of Multiple Robot Navigation scenario
simulation_app = SimulationApp(CONFIG)
import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.storage.native import get_assets_root_path

# enable ROS2 bridge extension
app_utils.enable_extension("isaacsim.ros2.bridge")

simulation_app.update()

# Locate assets root folder to load sample
try:
    assets_root_path = get_assets_root_path()
except RuntimeError as exc:
    carb.log_error(f"Could not find Isaac Sim assets folder: {exc}")
    simulation_app.close(exit_code=1)
    sys.exit(1)

usd_path = assets_root_path + ENV_USD_PATH

omni.usd.get_context().open_stage(usd_path, None)

# Wait two frames so that stage starts loading
simulation_app.update()
simulation_app.update()

print("Loading stage...")
while stage_utils.is_stage_loading():
    simulation_app.update()
print("Loading Complete")

stage = omni.usd.get_context().get_stage()
for name in ("dd100_1", "dd100_2", "dd100_3"):
    root = f"/World/{name}"
    chassis = f"{root}/Geometry/base_link/chassis_link"
    for path in (
        chassis,
        f"{root}/ROS_Drive",
        f"{root}/ROS_OdomTF",
        f"{chassis}/front_0_mount/post_0_link/post_0_mount/camera_0_camera_link/ROS_Camera",
    ):
        if not stage.GetPrimAtPath(path).IsValid():
            carb.log_error(f"Missing DD100 scene binding: {path}")
            simulation_app.close(exit_code=1)
            sys.exit(1)

stage_utils.set_stage_units(meters_per_unit=1.0)
SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")

frame = 0

# need to initialize physics getting any articulation..etc
app_utils.play()

simulation_app.update()

while simulation_app.is_running() and frame < 10:

    simulation_app.update()
    frame = frame + 1

app_utils.stop()
simulation_app.update()
print("DD100_HOSPITAL_SMOKE_OK: three robot bindings, play, ten updates, stop", flush=True)
simulation_app.close()
