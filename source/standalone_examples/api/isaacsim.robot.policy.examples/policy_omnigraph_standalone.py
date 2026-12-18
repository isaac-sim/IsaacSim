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

"""Spawn a shipped locomotion robot on a ground plane and control it through OmniGraph."""

import argparse
import math
import traceback

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--robot", choices=["h1", "go2", "spot", "anymal"], default="h1")
parser.add_argument("--engine", choices=["physx", "newton"], default="physx")
parser.add_argument("--device", choices=["cpu", "cuda"], default="cuda")
parser.add_argument(
    "--command",
    type=float,
    nargs=3,
    default=[0.0, 0.0, 0.0],
    metavar=("VX", "VY", "YAW_RATE"),
    help="Base-frame X/Y velocity (m/s) and yaw rate (rad/s)",
)
parser.add_argument("--headless", action="store_true")
parser.add_argument("--play", action="store_true", help="Start playback automatically instead of waiting for Play")
parser.add_argument("--test", action="store_true", help="Run 300 app frames, verify policy execution, then exit")
args, unknown = parser.parse_known_args()
if not all(math.isfinite(value) for value in args.command):
    parser.error("--command values must be finite")

extra_args = [f"--/exts/isaacsim.core.simulation_manager/default_engine={args.engine}"]
if not args.headless:
    extra_args.extend(["--enable", "omni.graph.window.action"])
if args.engine == "newton":
    extra_args.extend(["--enable", "isaacsim.physics.newton", "--enable", "isaacsim.physics.newton.tensors"])
simulation_app = SimulationApp({"headless": args.headless, "extra_args": extra_args})

import numpy as np
import omni.graph.core as og
import omni.usd
from isaacsim.core.experimental.objects import DistantLight, GroundPlane
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.core.rendering_manager import RenderingManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.viewports import set_camera_view

app_utils.enable_extension("isaacsim.robot.policy.examples")

from isaacsim.robot.policy.examples import (
    RobotPolicyRunner,
    create_policy_graph,
    get_anymal_spec,
    get_go2_spec,
    get_h1_spec,
    get_spot_spec,
)
from isaacsim.robot.policy.examples.ogn.OgnRunRobotPolicyDatabase import OgnRunRobotPolicyDatabase
from pxr import UsdGeom, UsdPhysics

spawner = None
exit_code = 1
try:
    app_utils.stop()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(1000000)
    UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    GroundPlane("/World/Ground")
    DistantLight("/World/Light").set_intensities(3000)
    SimulationManager.set_physics_sim_device(args.device)

    presets = {"h1": get_h1_spec, "go2": get_go2_spec, "spot": get_spot_spec, "anymal": get_anymal_spec}
    spec = presets[args.robot]()
    robot_path = f"/World/{args.robot}"
    spawner = RobotPolicyRunner(spec, prim_path=robot_path)
    robot = spawner.spawn()
    timing = spawner.env_config.timing
    SimulationManager.set_physics_dt(timing.physics_dt)
    RenderingManager.set_dt(timing.physics_dt * timing.render_interval)

    # Presets supply the robot USD, matching artifacts, and trusted model digest.
    create_policy_graph(robot_path, spec.engines[args.engine], command=args.command)
    spawner.close()
    graph_path = f"{robot_path}/ControllerGraph"
    if not args.headless:
        from omni.graph.window.action import ActionGraphExtension

        omni.usd.get_context().get_selection().set_selected_prim_paths([graph_path], True)
        ActionGraphExtension.show_graph([stage.GetPrimAtPath(graph_path)])
    node = og.Controller.node(f"{graph_path}/Policy")
    state = OgnRunRobotPolicyDatabase.get_internal_state(node, node.get_graph_instance_id())
    set_camera_view(eye=[4.0, 4.0, 2.5], target=[0.0, 0.0, 0.7])
    print(f"Loaded {args.robot} with {args.engine}: {spec.engines[args.engine].model_path}")

    if args.play or args.test:
        app_utils.play()
    frame = 0
    while simulation_app.is_running() and (not args.test or frame < 300):
        simulation_app.update()
        if state.failed:
            raise RuntimeError("Policy graph failed; see the OmniGraph error above.")
        frame += 1
    if args.test:
        if state.runner is None or SimulationManager.get_num_physics_steps() < 100:
            raise RuntimeError("The policy graph did not execute enough physics steps.")
        if not np.isfinite(robot.get_world_poses()[0].numpy()).all():
            raise RuntimeError("The robot pose contains nonfinite values.")
        print(f"Policy graph smoke test passed: {args.robot}, {args.engine}")
    exit_code = 0
except Exception:
    traceback.print_exc()
finally:
    app_utils.stop()
    if spawner is not None:
        spawner.close()
    simulation_app.close(exit_code=exit_code)
