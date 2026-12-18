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

"""A LEAPP joint-position/setpoint to effort example, with a local one-joint scene."""

from __future__ import annotations

import argparse
import traceback
from pathlib import Path

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--policy", type=Path, help="Existing demo YAML; otherwise export the local demo first")
parser.add_argument("--export-dir", type=Path, default=Path("_build/leapp_joint_effort"))
parser.add_argument("--headless", action="store_true")
parser.add_argument("--steps", type=int, help="Optional total step limit; otherwise run until the window is closed")
args = parser.parse_args()
if args.steps is not None and args.steps < 1:
    parser.error("--steps must be positive")
app = SimulationApp({"headless": args.headless})

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import warp as wp
from isaacsim.core.experimental.objects import DomeLight
from isaacsim.core.experimental.prims import Articulation, XformPrim
from isaacsim.core.rendering_manager import RenderingManager
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade


def export_demo_policy(directory: Path) -> Path:
    """Export a deterministic proportional policy, without training.

    Args:
        directory: Directory in which to create the export bundle.

    Returns:
        The generated YAML path.

    Example:

        .. code-block:: python

            path = export_demo_policy(Path("_build/leapp_joint_effort"))
    """
    # <start-export-setup>
    import leapp
    import torch

    # Avoid the TorchScript NVRTC architecture error on DGX Spark (GB10).
    is_dgx_spark = torch.cuda.is_available() and "GB10" in torch.cuda.get_device_name()
    export_backend = "onnx-dynamo" if is_dgx_spark else "jit-trace"
    leapp.start("joint_effort", save_path=str(directory))
    # <end-export-setup>
    try:
        # Run two sample inputs so LEAPP can capture and validate the computation.
        for measured_position_m in (0.0, 0.25):
            # <start-export-inputs>
            # Sample values: where the slider is, and where we want it to go.
            measured_sample = torch.tensor([[measured_position_m]])
            target_sample = torch.tensor([[0.5]])  # Target position: 0.5 m.

            # Describe the two dimensions of each [1, 1] position tensor, in order.
            axes = [
                # First dimension: which robot the values belong to (one robot here).
                leapp.Axis(leapp.AxisKind.SYSTEM),
                # Second dimension: which joint each value belongs to (only "slider" here).
                leapp.Axis(leapp.AxisKind.ELEMENT, ["slider"]),
            ]

            # A measured joint position (is_setpoint defaults to False).
            measured_input = leapp.joint_position("measured_position", measured_sample, axes=axes)

            # A requested joint position: mark it explicitly as a setpoint.
            target_input = leapp.joint_position(
                "target_position",
                target_sample,
                axes=axes,
                is_setpoint=True,
            )

            # Register both inputs and use the returned tensors in the policy.
            measured, target = leapp.annotate.input_tensors("policy", [measured_input, target_input])
            # <end-export-inputs>
            # <start-export-output>
            effort = 8.0 * (target - measured)
            leapp.annotate.output_tensors(
                "policy", [leapp.joint_effort("effort", effort, axes=axes)], export_with=export_backend
            )
            # <end-export-output>
    finally:
        # Always end recording, even if evaluating the policy raises an error.
        leapp.stop()
    # <start-export-compile>
    # Write the model and YAML, and check the export against the recorded samples.
    leapp.compile_graph(visualize=False, validate=True, strict=True)
    # <end-export-compile>
    return directory / "joint_effort" / "joint_effort.yaml"


def _create_scene() -> tuple[Articulation, XformPrim]:
    """Create a cube on a horizontal prismatic joint, without downloading assets."""
    stage = stage_utils.get_current_stage()
    UsdGeom.Xform.Define(stage, "/World")
    root = UsdGeom.Xform.Define(stage, "/World/Robot")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    base = UsdGeom.Xform.Define(stage, "/World/Robot/Base")
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    UsdPhysics.MassAPI.Apply(base.GetPrim()).CreateMassAttr(1.0)
    fixed = UsdPhysics.FixedJoint.Define(stage, "/World/Robot/world_fixed")
    fixed.CreateBody1Rel().SetTargets([base.GetPath()])
    body = UsdGeom.Cube.Define(stage, "/World/Robot/Body")
    body.CreateSizeAttr(0.2)
    body.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.5))
    body.CreateDisplayColorAttr([Gf.Vec3f(0.0, 0.0, 1.0)])
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(1.0)
    joint = UsdPhysics.PrismaticJoint.Define(stage, "/World/Robot/slider")
    joint.CreateBody0Rel().SetTargets([base.GetPath()])
    joint.CreateBody1Rel().SetTargets([body.GetPath()])
    joint.CreateAxisAttr("X")
    joint.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0.5))
    joint.CreateLowerLimitAttr(-1.0)
    joint.CreateUpperLimitAttr(1.0)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
    drive.CreateStiffnessAttr(0.0)
    drive.CreateDampingAttr(6.0)  # Physical damping; velocity is not a policy input.
    drive.CreateMaxForceAttr(100.0)
    DomeLight("/World/Light").set_intensities(2500.0)
    target = UsdGeom.Cube.Define(stage, "/World/Target")
    target.CreateSizeAttr(0.05)
    target.AddTranslateOp().Set(Gf.Vec3d(0.5, 0, 0.7))
    target.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.0, 0.0)])
    # Use explicit opaque, matte materials instead of viewport fallback shading.
    for cube, color in ((body, (0.0, 0.0, 1.0)), (target, (1.0, 0.0, 0.0))):
        cube.CreateDisplayOpacityAttr([1.0])
        material = UsdShade.Material.Define(stage, f"/World/Looks/{cube.GetPrim().GetName()}")
        shader = UsdShade.Shader.Define(stage, f"{material.GetPath()}/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)

    from omni.kit.viewport.utility import get_active_viewport
    from omni.kit.viewport.utility.camera_state import ViewportCameraState

    viewport = get_active_viewport()
    if viewport is not None:
        camera = ViewportCameraState(viewport=viewport)
        camera.set_position_world(Gf.Vec3d(1.5, -2, 1.5), True)
        camera.set_target_world(Gf.Vec3d(0.25, 0, 0.5), True)
    robot = Articulation("/World/Robot", reset_xform_op_properties=False)
    SimulationManager.set_physics_dt(1.0 / 120.0)
    return robot, XformPrim("/World/Target", reset_xform_op_properties=True)


def run_example(app: SimulationApp, export_path: Path, steps: int | None = None) -> None:
    """Run the policy on a slider and check its outputs against the demo's equation.

    Args:
        app: Running SimulationApp instance.
        export_path: YAML produced by export_demo_policy.
        steps: Optional total simulation step limit across resets. By default, run until the window is closed.

    Stop keeps the window open and resets the slider and controller on the next Play.
    Pause preserves the current state for resume.

    Example:

        .. code-block:: python

            run_example(simulation_app, Path("_build/leapp_joint_effort/joint_effort/joint_effort.yaml"))
    """
    stage_utils.create_new_stage()
    robot, target = _create_scene()
    app_utils.play()
    RenderingManager.render()
    # <start-controller>
    from isaacsim.robot_motion.leapp_deploy import LeappController, create_minimal_robot_spec

    spec = create_minimal_robot_spec(export_path)
    controller = LeappController(export_path, robot_spec=spec)
    # <end-controller>
    joint_indices = robot.get_dof_indices(spec.joint_space)
    robot.set_default_state(dof_positions=0.0, dof_velocities=0.0, dof_efforts=0.0)
    controller.reset(t=0.0)
    max_error = 0.0
    step = 0
    total_steps = 0
    reset_pending = False
    while app.is_running() and (steps is None or total_steps < steps):
        # Stop invalidates the physics view. Wait for Play to recreate it before resetting.
        if app_utils.is_stopped():
            reset_pending = True
        # Keep the UI responsive while stopped or paused, without advancing the simulation.
        if not app_utils.is_playing():
            RenderingManager.render()
            continue
        # Play can arrive during render, which suppresses automatic physics initialization.
        if not robot.is_physics_tensor_entity_valid():
            SimulationManager.initialize_physics()
            if not robot.is_physics_tensor_entity_valid():
                RenderingManager.render()
                continue
        if reset_pending:
            robot.reset_to_default_state()
            controller.reset(t=0.0)
            step = 0
            reset_pending = False
        # <start-policy-step>

        # Read the robot's measured joint position.
        positions = robot.get_dof_positions(dof_indices=joint_indices).numpy()[0]

        # Put the measured position into a RobotState for the policy.
        estimated_state = spec.joint_state(
            positions=wp.array(positions, dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )

        # <start-setpoint>
        # Read the movable target's X position and use it as the joint setpoint.
        target_positions, _ = target.get_world_poses()
        target_position = target_positions.numpy()[0, 0]
        setpoint_state = spec.joint_state(
            positions=wp.array([target_position], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        # <end-setpoint>

        # Run the policy using the measured state and the target state.
        desired_state = controller.forward(
            estimated_state=estimated_state,
            setpoint_state=setpoint_state,
            t=step / 120.0,
        )

        # Check that the policy returned joint commands.
        if desired_state is None or desired_state.joints is None:
            raise RuntimeError("The policy did not return joint efforts")

        # Apply the returned efforts to the matching robot joints.
        robot.set_dof_efforts(
            desired_state.joints.efforts,
            dof_indices=robot.get_dof_indices(desired_state.joints.effort_names),
        )
        # <end-policy-step>
        actual = desired_state.joints.efforts.numpy()
        expected = 8.0 * (np.float32(target_position) - positions)
        np.testing.assert_allclose(actual, expected, atol=1e-6, rtol=1e-5)
        max_error = max(max_error, float(np.max(np.abs(actual - expected))))
        SimulationManager.step()
        RenderingManager.render()
        step += 1
        total_steps += 1
    print(f"LEAPP joint-effort example completed {total_steps} steps; maximum effort error={max_error:.9g}")
    if app.is_running():
        app_utils.stop()


exit_code = 0
try:
    if not app_utils.enable_extension("isaacsim.robot_motion.leapp_deploy"):
        raise RuntimeError("Could not enable isaacsim.robot_motion.leapp_deploy")
    path = args.policy or export_demo_policy(args.export_dir.resolve())
    print(f"LEAPP export: {path}")
    run_example(app, path, args.steps)
except Exception:
    traceback.print_exc()
    exit_code = 1
    raise
finally:
    app.close(exit_code=exit_code)
