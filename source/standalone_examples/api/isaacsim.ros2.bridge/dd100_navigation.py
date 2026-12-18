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

"""Run the Clearpath Dingo-D (DD100) ROS 2 navigation scenarios.

The warehouse scenario has one robot. The hospital and office scenarios have three robots in the
namespaces ``dd100_1``, ``dd100_2``, and ``dd100_3``. Start Nav2 with the ``isaacsim_clearpath_nav2``
launch files ``dd100_navigation.launch.xml`` or ``multiple_robot_dd100_navigation_<environment>.launch.xml``.
"""

import argparse
import sys

SCENARIOS = {
    "warehouse": ("/Isaac/Samples/ROS2/Scenario/dd100_warehouse_navigation.usda", ["dd100"]),
    "hospital": (
        "/Isaac/Samples/ROS2/Scenario/multiple_robot_dd100_hospital_navigation.usda",
        ["dd100_1", "dd100_2", "dd100_3"],
    ),
    "office": (
        "/Isaac/Samples/ROS2/Scenario/multiple_robot_dd100_office_navigation.usda",
        ["dd100_1", "dd100_2", "dd100_3"],
    ),
}

parser = argparse.ArgumentParser()
parser.add_argument("--test", default=False, action="store_true", help="Run in test mode")
parser.add_argument(
    "--environment", type=str, choices=list(SCENARIOS), default="warehouse", help="Choice of navigation environment."
)
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"renderer": "RealTimePathTracing", "headless": False})

import carb
import isaacsim.core.experimental.utils.app as app_utils
import omni.usd
from isaacsim.core.experimental.utils.app import enable_extension
from isaacsim.core.experimental.utils.stage import is_stage_loading
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.storage.native import get_assets_root_path

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

assets_root_path = get_assets_root_path()
if assets_root_path is None:
    carb.log_error("Could not find Isaac Sim assets folder")
    simulation_app.close(exit_code=1)
    sys.exit(1)

usd_path, robots = SCENARIOS[args.environment]
omni.usd.get_context().open_stage(assets_root_path + usd_path)
simulation_app.update()
print("Loading stage...")
while is_stage_loading():
    simulation_app.update()
print("Loading Complete")

stage = omni.usd.get_context().get_stage()
missing = [name for name in robots if not stage.GetPrimAtPath(f"/World/{name}").IsValid()]
if missing:
    carb.log_error(f"Robots not found in {usd_path}: {missing}")
    simulation_app.close(exit_code=1)
    sys.exit(1)

SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")
simulation_app.update()
app_utils.play()
simulation_app.update()

frame_count = 0
while simulation_app.is_running():
    simulation_app.update()
    frame_count += 1
    if args.test and frame_count >= 60:
        break

app_utils.stop()
simulation_app.close()
