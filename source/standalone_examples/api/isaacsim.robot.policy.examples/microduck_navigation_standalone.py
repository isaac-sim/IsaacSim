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

"""Navigate the Pollen Robotics MicroDuck through a cluttered corner on Newton.

The robot runs the public Isaac Lab flat-terrain velocity policy through the generic
:class:`RobotPolicyRunner`. A motion-generation goal navigator plans around the props and turns
each goal into velocity commands. The script visits goal presets in order.
For click-to-place goals, use the interactive MicroDuck example in the examples browser.
"""

import argparse

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="MicroDuck goal navigation.")
parser.add_argument("--test", default=False, action="store_true", help="Run in test mode")
args, unknown = parser.parse_known_args()

extra_args = [
    "--/exts/isaacsim.core.simulation_manager/default_engine=newton",
    "--enable",
    "isaacsim.physics.newton",
    "--enable",
    "isaacsim.physics.newton.tensors",
]
simulation_app = SimulationApp({"headless": args.test, "extra_args": extra_args})

import math

import omni.timeline
import omni.usd
from isaacsim.core.experimental.utils.stage import define_prim, set_stage_units, set_stage_up_axis
from isaacsim.core.rendering_manager import RenderingManager, ViewportManager
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
from isaacsim.robot.policy.examples.interactive.microduck.driver import NavigationDriver
from isaacsim.robot.policy.examples.interactive.microduck.scene import (
    GOAL_PRESETS,
    OVERVIEW_EYE,
    OVERVIEW_TARGET,
    build_scene,
    set_goal_marker_position,
)
from isaacsim.robot.policy.examples.utils.navigation import NavigationMode
from isaacsim.storage.native import get_assets_root_path

GOALS = ["Behind wall", "East bay", "North-east", "Table front", "Home"]
GOAL_TIMEOUT = 45.0  # simulated seconds allowed per goal
HOLD_BEFORE_NEXT_GOAL = 1.5  # simulated seconds the robot holds at a goal before it gets the next one

goals = GOALS[:2] if args.test else GOALS

set_stage_up_axis("Z")
set_stage_units(meters_per_unit=1.0)
assets_root_path = get_assets_root_path()
if assets_root_path is None:
    raise RuntimeError("Could not find the Isaac Sim assets folder.")
define_prim("/World/PhysicsScene", "PhysicsScene")
SimulationManager.set_physics_sim_device("cuda")

driver = NavigationDriver(build_scene(assets_root_path))
driver.spawn()
RenderingManager.set_dt(driver.runner.env_config.timing.render_interval * driver.runner.physics_dt)
SimulationManager.set_physics_dt(driver.runner.physics_dt)
ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=list(OVERVIEW_EYE), target=list(OVERVIEW_TARGET))
physics_callback_id = SimulationManager.register_callback(lambda dt, _: driver.step(dt), IsaacEvents.POST_PHYSICS_STEP)
stage = omni.usd.get_context().get_stage()
timeline = omni.timeline.get_timeline_interface()
timeline.play()

reached = 0
goal_index = -1
goal_started = 0.0
arrived_at: float | None = None
while simulation_app.is_running() and not driver.failed:
    simulation_app.update()
    if driver.pose is None:
        continue
    now, navigator = driver.time, driver.navigator
    if goal_index < 0 or (arrived_at is not None and now - arrived_at >= HOLD_BEFORE_NEXT_GOAL):
        goal_index += 1
        if goal_index == len(goals):
            break
        goal = GOAL_PRESETS[goals[goal_index]]
        set_goal_marker_position(stage, goal)
        navigator.set_goal(goal)
        goal_started, arrived_at = now, None
        print(f"Goal {goals[goal_index]!r} at {goal}")
    if arrived_at is not None:
        continue
    distance = math.dist(goal, driver.pose.position[:2])
    if navigator.mode == NavigationMode.HOLD and distance < navigator.config.arrive_radius:
        reached += 1
        arrived_at = now
        print(f"  reached in {now - goal_started:.1f} s (error {distance:.3f} m, restarts {navigator.restarts})")
    elif now - goal_started > GOAL_TIMEOUT:
        arrived_at = now
        print(f"  timed out at {distance:.2f} m (mode {navigator.mode.name}, notice {navigator.notice!r})")

SimulationManager.deregister_callback(physics_callback_id)
timeline.stop()
driver.close()
print(f"Reached {reached} of {len(goals)} goals; restarts {driver.navigator.restarts}; failed {driver.failed}")
# Fast shutdown exits inside close(), so pass the test result as the exit code.
simulation_app.close(exit_code=int(args.test and (driver.failed or reached != len(goals))))
