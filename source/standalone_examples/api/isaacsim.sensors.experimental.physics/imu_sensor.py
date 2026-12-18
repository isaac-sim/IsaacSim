# SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Demonstrate experimental IMU sensor usage."""

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import argparse
import sys

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
from isaacsim.core.experimental.objects import DistantLight, GroundPlane
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.experimental.wheeled_robots.controllers import DifferentialController
from isaacsim.sensors.experimental.physics import IMU, IMUSensor
from isaacsim.storage.native import get_assets_root_path

parser = argparse.ArgumentParser()
parser.add_argument("--test", default=False, action="store_true", help="Run in test mode")
args, unknown = parser.parse_known_args()

stage_utils.set_stage_units(meters_per_unit=1.0)
GroundPlane("/World/GroundPlane")
DistantLight("/World/DistantLight").set_intensities(1000)

assets_root_path = get_assets_root_path()
if assets_root_path is None:
    carb.log_error("Could not find Isaac Sim assets folder")
    simulation_app.close()
    sys.exit()

# Control DD100 directly without its bundled ROS graphs or active sensors.
stage_utils.get_current_stage().GetRootLayer().expressionVariables = {"ROS": False}
asset_path = assets_root_path + "/Isaac/Robots/Clearpath/DD100/dd100.usda"
stage_utils.add_reference_to_stage(usd_path=asset_path, path="/World/dd100")

my_dd100 = Articulation("/World/dd100/Geometry/base_link/chassis_link")
wheel_dof_names = ["front_left_wheel_joint", "front_right_wheel_joint"]

my_controller = DifferentialController(wheel_radius=0.049, wheel_base=0.4523)


imu_sensor = IMUSensor(
    IMU.create(
        "/World/dd100/Geometry/base_link/chassis_link/imu_sensor",
        translations=np.array([[0.0, 0.0, 0.0]]),
    )
)

SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")
app_utils.play()
app_utils.update_app(steps=2)

i = 0
reset_needed = False
while simulation_app.is_running():
    simulation_app.update()
    if not app_utils.is_playing() and not reset_needed:
        reset_needed = True
    if app_utils.is_playing():
        wheel_dof_indices = my_dd100.get_dof_indices(wheel_dof_names)
        if reset_needed:
            app_utils.stop()
            app_utils.update_app(steps=5)
            app_utils.play()
            app_utils.update_app(steps=5)
            reset_needed = False
        print(imu_sensor.get_data())
        if i >= 0 and i < 1000:
            # forward
            wheel_velocities = my_controller.forward([0.05, 0])
        elif i >= 1000 and i < 1265:
            # rotate
            wheel_velocities = my_controller.forward([0.0, np.pi / 12])
        elif i >= 1265 and i < 2000:
            # forward
            wheel_velocities = my_controller.forward([0.05, 0])
        elif i == 2000:
            i = 0
            if args.test:
                break
        i += 1
        # Apply wheel velocities via DOF velocity targets
        my_dd100.set_dof_velocity_targets(wheel_velocities, dof_indices=wheel_dof_indices)

simulation_app.close()
