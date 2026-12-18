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

"""Drive an SO101 through shared controller graph nodes and record measured motion.

Run with the owning build's python.sh. Required: --asset /path/to/so101_new_calib.usda.
Use --extension-path to load a separately staged isaacsim.robot_motion.nodes extension.
The output directory contains a portable asset copy, graph stage, MP4, and measured traces.
Rerun this script to register the example factories when recreating the graph session.
"""

from __future__ import annotations

import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--asset", type=Path, required=True)
parser.add_argument("--output", type=Path, required=True)
parser.add_argument("--extension-path", type=Path)
parser.add_argument("--frames", type=int, default=240)
args, _ = parser.parse_known_args()

asset_dir = args.asset.parent.resolve()
output_dir = args.output.resolve()
asset_copy_dir = (output_dir / "assets").resolve()
if (
    output_dir.is_relative_to(asset_dir)
    or asset_copy_dir.is_relative_to(asset_dir)
    or asset_dir.is_relative_to(asset_copy_dir)
):
    parser.error("--output must use a separate directory from the robot assets, such as a sibling directory.")

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "width": 960, "height": 720, "renderer": "RayTracedLighting"})

import json
import shutil
import subprocess

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.replicator.core as rep
import omni.usd
import warp as wp
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics

manager = omni.kit.app.get_app().get_extension_manager()
if args.extension_path:
    manager.add_path(str(args.extension_path.resolve()))
if not manager.set_extension_enabled_immediate("isaacsim.robot_motion.nodes", True):
    raise RuntimeError("Could not enable isaacsim.robot_motion.nodes.")

from isaacsim.robot_motion.nodes import register_controller_factory, unregister_controller_factory

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


class DemoJointController(mg.BaseController):
    """Produce arm position targets or gripper feedback effort through the shared API.

    Args:
        robot_spec: Complete SO101 interface shared by both controller instances.
        mode: Either arm_position or gripper_effort.
    """

    def __init__(self, *, robot_spec: mg.RobotSpec, mode: str) -> None:
        self._spec = robot_spec
        self.mode = mode
        if mode not in ("arm_position", "gripper_effort"):
            raise ValueError("Unknown example mode.")

    @property
    def robot_spec(self) -> mg.RobotSpec:
        """Shared SO101 robot interface."""
        return self._spec

    def reset(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> bool:
        """Accept initialization once measured state is available.

        Args:
            estimated_state: Current measured joint positions and velocities.
            setpoint_state: Optional setpoint, unused by this autonomous demonstration.
            t: Current simulation time in seconds.
            **kwargs: Additional runtime arguments, unused by this demonstration.

        Returns:
            Whether measured joints are available.
        """
        return estimated_state is not None and estimated_state.joints is not None

    def forward(
        self,
        *,
        estimated_state: mg.RobotState | None = None,
        setpoint_state: mg.RobotState | None = None,
        t: float,
        **kwargs: object,
    ) -> mg.RobotState | None:
        """Compute desired arm positions or measured-feedback gripper torque.

        Args:
            estimated_state: Current measured joint positions and velocities.
            setpoint_state: Optional setpoint, unused by this autonomous demonstration.
            t: Current simulation time in seconds.
            **kwargs: Additional runtime arguments, unused by this demonstration.

        Returns:
            Sparse desired joint state, or None when measurements are unavailable.
        """
        if estimated_state is None or estimated_state.joints is None:
            return None
        phase = 2.0 * np.pi * t / 6.0
        if self.mode == "arm_position":
            ramp = min(t / 1.0, 1.0)
            targets = ramp * np.array(
                [
                    0.65 * np.sin(phase),
                    -0.35 + 0.25 * np.sin(phase),
                    0.45 * np.sin(phase + 0.5),
                    -0.35 * np.sin(phase),
                    0.65 * np.sin(phase * 1.5),
                ],
                dtype=np.float32,
            )
            return self.robot_spec.joint_state(
                names=JOINTS[:5], positions=wp.array(targets, dtype=wp.float32, device="cpu"), as_robot_state=True
            )
        joints = estimated_state.joints
        q = float(joints.data_array.numpy()[0, 5])
        qd = float(joints.data_array.numpy()[1, 5])
        target = 0.55 + 0.45 * np.sin(phase * 2.0)
        torque = float(np.clip(0.04 * (target - q) - 0.0015 * qd, -0.04, 0.04))
        return self.robot_spec.joint_state(
            names=["gripper"], efforts=wp.array([torque], dtype=wp.float32, device="cpu"), as_robot_state=True
        )


def create_scene(output: Path, asset_source: Path) -> None:
    """Copy the supplied robot and author a lit physics scene with a close camera.

    Args:
        output: Directory containing the portable scene and robot package.
        asset_source: Directory containing the source robot package.
    """
    output.mkdir(parents=True, exist_ok=True)
    shutil.copytree(asset_source, output / "assets", dirs_exist_ok=True)
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    stage.GetRootLayer().Export(str(output / "so101_controller_graph.usda"))
    context.open_stage(str(output / "so101_controller_graph.usda"))
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    robot = stage.DefinePrim("/World/Robot", "Xform")
    robot.GetReferences().AddReference("./assets/" + args.asset.name)
    robot.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint):
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            is_gripper = prim.GetName() == "gripper"
            drive.CreateStiffnessAttr().Set(0.0 if is_gripper else 20.0)
            drive.CreateDampingAttr().Set(0.0 if is_gripper else 1.0)
    floor = UsdGeom.Cube.Define(stage, "/World/Table")
    floor.CreateSizeAttr().Set(1.0)
    xf = UsdGeom.Xformable(floor)
    xf.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.035))
    xf.AddScaleOp().Set(Gf.Vec3f(1.4, 1.4, 0.06))
    floor.CreateDisplayColorAttr().Set([Gf.Vec3f(0.18, 0.22, 0.28)])
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    dome = UsdLux.DomeLight.Define(stage, "/World/Dome")
    dome.CreateIntensityAttr().Set(350)
    sun = UsdLux.DistantLight.Define(stage, "/World/Key")
    sun.CreateIntensityAttr().Set(1200)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 20, 30))
    camera = UsdGeom.Camera.Define(stage, "/World/Camera")
    camera.CreateFocalLengthAttr().Set(28.0)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(0.95, -1.1, 0.75), Gf.Vec3d(0, 0, 0.2), Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(camera).AddTransformOp().Set(view.GetInverse())


def create_graph() -> og.Graph:
    """Author construction, measurement, two shared runtimes, merge, and application.

    Returns:
        The graph saved in the scene and evaluated by playback ticks.
    """
    keys = og.Controller.Keys
    prefix = "isaacsim.robot_motion.nodes."
    create = [
        ("Tick", "omni.graph.action.OnPlaybackTick"),
        ("Clock", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("Spec", prefix + "CreateRobotSpec"),
        ("Arm", prefix + "CreateController"),
        ("Gripper", prefix + "CreateController"),
        ("Measured", prefix + "ReadRobotState"),
        ("ArmRuntime", prefix + "ControllerRuntime"),
        ("GripperRuntime", prefix + "ControllerRuntime"),
        ("Merge", prefix + "MergeRobotStates"),
        ("Commands", prefix + "RobotStateToJointCommands"),
        ("Apply", "isaacsim.core.nodes.IsaacArticulationController"),
    ]
    values = [
        ("Spec.inputs:jointNames", JOINTS),
        ("Measured.inputs:robotPath", "/World/Robot"),
        ("Apply.inputs:robotPath", "/World/Robot"),
    ]
    connects = [
        ("Tick.outputs:tick", "Spec.inputs:execIn"),
        ("Arm.outputs:controller", "ArmRuntime.inputs:controller"),
        ("Gripper.outputs:controller", "GripperRuntime.inputs:controller"),
        ("ArmRuntime.outputs:desiredState", "Merge.inputs:stateA"),
        ("GripperRuntime.outputs:desiredState", "Merge.inputs:stateB"),
        ("Merge.outputs:robotState", "Commands.inputs:robotState"),
    ]
    for name, mode in (("Arm", "arm_position"), ("Gripper", "gripper_effort")):
        values.extend(
            [(name + ".inputs:factory", "so101_demo"), (name + ".inputs:parameters", json.dumps({"mode": mode}))]
        )
        connects.append(("Spec.outputs:robotSpec", name + ".inputs:robotSpec"))
        connects.append(("Measured.outputs:robotState", name + "Runtime.inputs:estimatedState"))
    connects.append(("Spec.outputs:robotSpec", "Measured.inputs:robotSpec"))
    for name in ("Measured", "ArmRuntime", "GripperRuntime", "Merge", "Commands"):
        connects.append(("Clock.outputs:simulationTime", name + ".inputs:time"))
    for field in ("jointNames", "positionCommand", "velocityCommand", "effortCommand"):
        connects.append(("Commands.outputs:" + field, "Apply.inputs:" + field))
    chain = ["Spec", "Arm", "Gripper", "Measured", "ArmRuntime", "GripperRuntime", "Merge", "Commands", "Apply"]
    connects.extend((a + ".outputs:execOut", b + ".inputs:execIn") for a, b in zip(chain, chain[1:]))
    graph, _, _, _ = og.Controller.edit(
        {"graph_path": "/World/ControllerGraph", "evaluator_name": "execution"},
        {keys.CREATE_NODES: create, keys.SET_VALUES: values, keys.CONNECT: connects},
    )
    stage = omni.usd.get_context().get_stage()
    layout = {
        "Tick": (0, 0),
        "Clock": (0, -220),
        "Spec": (240, 0),
        "Arm": (480, 160),
        "Gripper": (480, -160),
        "Measured": (720, -300),
        "ArmRuntime": (960, 160),
        "GripperRuntime": (960, -160),
        "Merge": (1200, 0),
        "Commands": (1440, 0),
        "Apply": (1680, 0),
    }
    for name, position in layout.items():
        prim = stage.GetPrimAtPath("/World/ControllerGraph/" + name)
        prim.CreateAttribute("ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*position))
    return graph


def main() -> None:
    """Run physics, capture actual rendered frames, and validate measured joint motion."""
    output = output_dir
    create_scene(output, asset_dir)
    if not SimulationManager.switch_physics_engine("physx"):
        raise RuntimeError("The SO101 example requires PhysX.")
    register_controller_factory("so101_demo", DemoJointController)
    create_graph()
    stage = omni.usd.get_context().get_stage()
    stage.GetRootLayer().Save()  # Save before evaluation so transient handles remain zero on disk.
    SimulationManager.setup_simulation(dt=1.0 / 60.0)
    rep.orchestrator.set_capture_on_play(False)
    product = rep.create.render_product("/World/Camera", (960, 720))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([product])
    app_utils.play()
    app.update()
    robot = Articulation("/World/Robot")
    traces = []
    frames = output / "frames"
    frames.mkdir(exist_ok=True)
    from PIL import Image

    for i in range(args.frames * 2):
        app.update()
        if i % 2:
            continue
        q = robot.get_dof_positions(dof_indices=robot.get_dof_indices(JOINTS)).numpy().reshape(-1)
        traces.append(
            {
                "time": SimulationManager.get_simulation_time(),
                "positions": q.tolist(),
                "velocities": robot.get_dof_velocities(dof_indices=robot.get_dof_indices(JOINTS))
                .numpy()
                .reshape(-1)
                .tolist(),
            }
        )
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
        data = np.asarray(rgb.get_data())
        if not data.size:
            raise RuntimeError("Replicator produced no RGB frame.")
        Image.fromarray(data[:, :, :3]).save(frames / f"{len(traces)-1:05d}.png")
        commands = og.Controller.attribute("/World/ControllerGraph/Commands.outputs:effortCommand").get()
        traces[-1]["effort_command"] = float(commands[5])
        traces[-1]["position_targets"] = list(
            og.Controller.attribute("/World/ControllerGraph/Commands.outputs:positionCommand").get()[:5]
        )
        if i % 60 == 0:
            print(f"DEMO_FRAME {i} q={q.tolist()}", flush=True)
    app_utils.stop()
    rgb.detach([product])
    unregister_controller_factory("so101_demo")
    positions = np.array([row["positions"] for row in traces])
    spans = np.ptp(positions, axis=0)
    report = {
        "joint_names": JOINTS,
        "joint_motion_ranges_rad": spans.tolist(),
        "samples": traces,
        "physics_engine": SimulationManager.get_active_physics_engine(),
        "rendered_frames": len(list(frames.glob("*.png"))),
        "graph": "so101_controller_graph.usda",
        "control": {"arm": "position", "gripper": "effort"},
    }
    (output / "motion_evidence.json").write_text(json.dumps(report, indent=2))
    if not np.isfinite(positions).all() or not (spans[:5] > 0.1).all() or spans[5] < 0.05:
        raise RuntimeError(f"Measured motion validation failed: {spans.tolist()}")
    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-framerate",
            "30",
            "-i",
            str(frames / "%05d.png"),
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(output / "so101_controller_graph.mp4"),
        ],
        check=True,
    )
    print("MOTION_PROOF", json.dumps({"ranges": spans.tolist(), "output": str(output)}), flush=True)


try:
    main()
except Exception:
    import sys
    import traceback

    traceback.print_exc(file=sys.stdout)
    raise
finally:
    app.close()
