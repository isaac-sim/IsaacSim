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

"""Slide a Franka tool across a tilted table while controlling its pressing force.

Use the X, Y, and force sliders to change the operational-space target.
The tool's incoming fixed-joint wrench supplies sensor-frame force feedback.

Usage:
    # <start-snippet-run>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/operational_space.py
    # <end-snippet-run>
    # <start-snippet-run-live>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/operational_space.py --live-stiffness
    # <end-snippet-run-live>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/operational_space.py --test
"""

from __future__ import annotations

import argparse
import math
import traceback

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="Check two position/force targets headlessly.")
parser.add_argument(
    "--live-stiffness", action="store_true", help="Adjust X/Y motion stiffness using a live signal and slider."
)
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.test})

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.ui as ui
import warp as wp
from isaacsim.core.experimental.materials import RigidBodyMaterial
from isaacsim.core.experimental.objects import Cube, Sphere
from isaacsim.core.experimental.prims import Articulation, GeomPrim, RigidPrim, XformPrim
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot_motion.controllers import OperationalSpaceController
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SignalKey
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Sdf, UsdPhysics

if not args.test:
    from isaacsim.gui.components.element_wrappers import ScrollingWindow
    from isaacsim.gui.components.ui_utils import combo_floatfield_slider_builder

PHYSICS_DT = 1.0 / 240.0
# <start-snippet-table-frame>
# Tilt the surface 20 degrees toward the robot, keeping the center of its top face fixed.
TABLE_TOP = [0.5, 0.0, 0.35]
TABLE_ROTATION = wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), math.radians(-20.0))
TABLE_POSE = wp.transform(wp.vec3(*TABLE_TOP), TABLE_ROTATION)
# <end-snippet-table-frame>
TOOL_RADIUS = 0.025


def setup_scene(controlled_joint_names: list[str]) -> tuple[Articulation, XformPrim]:
    """Load the robot, mount a light spherical tool, and create a low-friction table."""
    SimulationManager.switch_physics_engine("physx")
    stage_utils.create_new_stage(template="default stage")
    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("Isaac Sim assets are unavailable; cannot load the Franka robot.")
    stage_utils.add_reference_to_stage(
        usd_path=assets_root + "/Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda",
        path="/World/Franka",
    )
    simulation_app.update()
    stage = stage_utils.get_current_stage(backend="usd")

    # Mount the tool beyond the fingers. Its center is also the fixed-joint sensor origin.
    hand_position, hand_orientation = XformPrim("/World/Franka/panda_hand").get_world_poses()
    quaternion = hand_orientation.numpy()[0]
    hand_pose = wp.transform(wp.vec3(*hand_position.numpy()[0]), wp.quat(*quaternion[1:], quaternion[0]))
    probe_position = wp.transform_point(hand_pose, wp.vec3(0.0, 0.0, 0.16))
    Sphere(
        "/World/Franka/probe",
        radii=TOOL_RADIUS,
        positions=list(probe_position),
        orientations=hand_orientation,
        colors=[0.9, 0.6, 0.1],
    )

    # Both physics backends infer the sphere inertia from its collider and authored mass.
    RigidPrim("/World/Franka/probe", masses=0.01)

    # The core API does not author joints; this fixed joint also supplies the wrench measurement.
    joint = UsdPhysics.FixedJoint.Define(stage, "/World/Franka/probe_mount")
    joint.CreateBody0Rel().SetTargets(["/World/Franka/panda_hand"])
    joint.CreateBody1Rel().SetTargets(["/World/Franka/probe"])
    joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.16))

    # <start-snippet-tool-frame>
    # The TCP is the sphere's tip; the wrapper shifts sensor moments from the center to this point.
    stage_utils.define_prim("/World/Franka/probe/tool", "Xform")
    tool = XformPrim("/World/Franka/probe/tool", translations=[0.0, 0.0, TOOL_RADIUS], reset_xform_op_properties=True)
    # <end-snippet-tool-frame>

    Cube(
        "/World/table",
        sizes=1.0,
        scales=[0.45, 0.5, 0.1],
        # Offset the box center below its top face along the tilted table normal.
        positions=list(wp.transform_point(TABLE_POSE, wp.vec3(0.0, 0.0, -0.05))),
        orientations=[TABLE_ROTATION[3], TABLE_ROTATION[0], TABLE_ROTATION[1], TABLE_ROTATION[2]],
        colors=[0.35, 0.45, 0.55],
    )
    material = RigidBodyMaterial(
        "/World/sliding_material", static_frictions=0.05, dynamic_frictions=0.05, restitutions=0.0
    )
    contact_shapes = GeomPrim(["/World/table", "/World/Franka/probe"], apply_collision_apis=True)
    contact_shapes.apply_physics_materials(material)
    contact_shapes.set_offsets(contact_offsets=0.001, rest_offsets=0.0)

    # <start-snippet-scene-settings>
    robot = Articulation("/World/Franka")
    arm_indices = robot.get_dof_indices(controlled_joint_names)

    # Effort control replaces the arm's PD drives. Matching armature keeps both dynamics models consistent.
    robot.set_dof_gains(stiffnesses=0.0, dampings=0.0, dof_indices=arm_indices)
    robot.set_dof_armatures(0.1)
    robot.set_dof_max_velocities(1000.0, dof_indices=arm_indices)

    # The core setter authors PhysX armature; the internal model reads `newton:armature`.
    for joint_path in robot.dof_paths[0]:
        stage.GetPrimAtPath(joint_path).CreateAttribute("newton:armature", Sdf.ValueTypeNames.Float).Set(0.1)

    # A small physics step resolves the stiff tool/table contact during force feedback.
    SimulationManager.setup_simulation(dt=PHYSICS_DT)
    # <end-snippet-scene-settings>

    if not args.test:
        ViewportManager.set_camera_view(ViewportManager.get_camera(), eye=[1.6, 1.4, 1.1], target=[0.4, 0.0, 0.4])
    return robot, tool


def setup_sliders() -> tuple[ScrollingWindow, list[ui.AbstractValueModel], ui.Label]:
    """Create table-plane position and pressing-force controls with a measured-force readout."""
    window = ScrollingWindow(title="Operational-space targets", width=450, height=220)
    models = []
    with window.frame:
        with ui.VStack(spacing=5):
            for label, initial, minimum, maximum in (
                ("X offset (m)", 0.0, -0.08, 0.08),
                ("Y offset (m)", 0.0, -0.08, 0.08),
                ("Press force (N)", 10.0, 0.0, 20.0),
            ):
                model, _ = combo_floatfield_slider_builder(
                    label=label,
                    default_val=initial,
                    min=minimum,
                    max=maximum,
                    step=0.001,
                )
                models.append(model)
            measured_label = ui.Label("Measured press force: 0.0 N")
    return window, models, measured_label


def setup_stiffness_slider() -> tuple[ui.Window, ui.AbstractValueModel]:
    """Create a slider for motion stiffness along the table's X and Y axes."""
    window = ui.Window("Operational-space motion stiffness", width=360, height=90, position_x=30, position_y=350)
    with window.frame:
        with ui.VStack(spacing=5):
            ui.Label("X/Y motion stiffness (1/s²)")
            slider = ui.FloatSlider(min=100.0, max=1000.0)
            slider.model.set_value(600.0)
    return window, slider.model


try:
    controlled_joint_names = [f"panda_joint{i}" for i in range(1, 8)]
    robot, tool = setup_scene(controlled_joint_names)

    if args.live_stiffness:
        # <start-snippet-live-controller>
        # Define a signal for six motion gains: translation XYZ, then rotation XYZ.
        stiffness_signal = SignalKey("tracking_gain", wp.float32, (6,))

        # Declare the signal so it can be included in the robot state.
        spec = RobotSpec(joint_space=robot.dof_names, site_space=["tool", "probe"], signals=[stiffness_signal])

        controlled_joint_names = [f"panda_joint{i}" for i in range(1, 8)]

        # The operational frame sits on the table: X/Y are tangential, and +Z is the outward normal.
        controller = OperationalSpaceController.from_usd_stage(
            stage=stage_utils.get_current_stage(backend="usd"),
            prim_path="/World/Franka",
            tool_prim_path="/World/Franka/probe/tool",
            sensor_prim_path="/World/Franka/probe",
            robot_spec=spec,
            controlled_joint_names=controlled_joint_names,
            operational_frame_pose_world=TABLE_POSE,
            # Read motion stiffness from this signal on every forward step.
            motion_stiffness=stiffness_signal,
            motion_damping=wp.spatial_vector(49.0, 49.0, 14.0, 49.0, 49.0, 49.0),
            use_wrench_feedforward=True,
            use_wrench_feedback=True,
            wrench_stiffness=0.5,
            wrench_selection_axes=wp.spatial_vector(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
            use_null_space_control=True,
            null_space_stiffness=10.0,
            null_space_damping=6.3,
            device="cpu",
        )
        # <end-snippet-live-controller>
        stiffness_window, stiffness_model = setup_stiffness_slider()
    else:
        # <start-snippet-robot-spec>
        spec = RobotSpec(joint_space=robot.dof_names, site_space=["tool", "probe"])
        # <end-snippet-robot-spec>

        # <start-snippet-controller>
        controlled_joint_names = [f"panda_joint{i}" for i in range(1, 8)]

        # The operational frame sits on the table: X/Y are tangential, and +Z is the outward normal.
        controller = OperationalSpaceController.from_usd_stage(
            stage=stage_utils.get_current_stage(backend="usd"),
            prim_path="/World/Franka",
            tool_prim_path="/World/Franka/probe/tool",
            sensor_prim_path="/World/Franka/probe",
            robot_spec=spec,
            controlled_joint_names=controlled_joint_names,
            operational_frame_pose_world=TABLE_POSE,
            motion_stiffness=wp.spatial_vector(600.0, 600.0, 50.0, 600.0, 600.0, 600.0),
            motion_damping=wp.spatial_vector(49.0, 49.0, 14.0, 49.0, 49.0, 49.0),
            use_wrench_feedforward=True,
            use_wrench_feedback=True,
            wrench_stiffness=0.5,
            wrench_selection_axes=wp.spatial_vector(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
            use_null_space_control=True,
            null_space_stiffness=10.0,
            null_space_damping=6.3,
            device="cpu",
        )
        # <end-snippet-controller>

    # <start-snippet-initialize>
    # Retain a bent-arm posture in the redundant joint space while the tool follows the task.
    app_utils.play()
    simulation_app.update()
    pose = wp.array([0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.7], dtype=wp.float32, device="cpu")
    robot.set_dof_positions(pose, dof_indices=robot.get_dof_indices(controlled_joint_names))
    robot.set_dof_velocities(0.0)
    posture = spec.joint_state(names=controlled_joint_names, positions=pose)
    sensor_indices = robot.get_link_indices("probe")
    controller.reset(t=0.0)
    # <end-snippet-initialize>

    if not args.test:
        window, models, measured_label = setup_sliders()

    step = 0
    samples = []
    while simulation_app.is_running() and (not args.test or step < 1200):
        if not app_utils.is_playing():
            simulation_app.update()
            continue
        if args.test:
            x, y, press_force = (0.0, 0.0, 10.0) if step < 600 else (0.03, 0.03, 20.0)
        else:
            x, y, press_force = [model.get_value_as_float() for model in models]

        if args.live_stiffness:
            # <start-snippet-live-setpoint>
            stiffness = stiffness_model.get_value_as_float()

            # Targets use the tilted table frame: negative Z presses into the surface.
            target = spec.state(
                sites=spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[x, y, 0.0]], dtype=wp.float32, device="cpu"),
                    orientations=wp.array([[0.0, 1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
                    forces=wp.array([[0.0, 0.0, -press_force]], dtype=wp.float32, device="cpu"),
                    moments=wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
                ),
                joints=posture,
                # Change X/Y stiffness; keep Z and orientation gains fixed.
                tracking_gain=wp.array(
                    [[stiffness, stiffness, 50.0, 600.0, 600.0, 600.0]], dtype=wp.float32, device="cpu"
                ),
            )
            # <end-snippet-live-setpoint>
        else:
            # <start-snippet-setpoint>
            # Targets use the tilted table frame: negative Z presses into the surface.
            target = spec.state(
                sites=spec.spatial_state(
                    names=["tool"],
                    positions=wp.array([[x, y, 0.0]], dtype=wp.float32, device="cpu"),
                    orientations=wp.array([[0.0, 1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
                    forces=wp.array([[0.0, 0.0, -press_force]], dtype=wp.float32, device="cpu"),
                    moments=wp.zeros((1, 3), dtype=wp.float32, device="cpu"),
                ),
                joints=posture,
            )
            # <end-snippet-setpoint>

        # <start-snippet-measured>
        # Read the tool's incoming joint wrench in its local frame, at its center (N and N*m).
        forces, moments = robot.get_link_incoming_joint_force(link_indices=sensor_indices)
        measured = spec.state(
            joints=spec.joint_state(positions=robot.get_dof_positions(), velocities=robot.get_dof_velocities()),
            sites=spec.spatial_state(names=["probe"], forces=forces.reshape((1, 3)), moments=moments.reshape((1, 3))),
        )
        # <end-snippet-measured>

        # <start-snippet-apply>
        desired = controller.forward(
            estimated_state=measured, setpoint_state=target, t=SimulationManager.get_simulation_time()
        )
        if desired is None:
            raise RuntimeError("Operational-space controller could not compute joint efforts.")
        robot.set_dof_efforts(desired.joints.efforts, dof_indices=robot.get_dof_indices(desired.joints.effort_names))
        # <end-snippet-apply>

        # Project the sensor force onto the table normal, including any tool orientation error.
        _, tool_orientations = tool.get_world_poses()
        quaternion = tool_orientations.numpy()[0]
        force_world = wp.quat_rotate(wp.quat(*quaternion[1:], quaternion[0]), wp.vec3(*forces.numpy()[0, 0]))
        table_normal = wp.quat_rotate(TABLE_ROTATION, wp.vec3(0.0, 0.0, 1.0))
        measured_press_force = -float(wp.dot(force_world, table_normal))
        if not args.test:
            measured_label.text = f"Measured press force: {measured_press_force:.1f} N"
        simulation_app.update()
        step += 1
        if args.test and args.live_stiffness and step in (150, 750):
            stiffness_model.set_value(300.0 if step == 150 else 800.0)

        if args.test:
            assert np.all(np.isfinite(robot.get_dof_positions().numpy())), "Non-finite joint state."
            if step % 600 > 480 or step % 600 == 0:
                samples.append(measured_press_force)
            if step in (600, 1200):
                position = tool.get_world_poses()[0].numpy()[0]
                position_operational = wp.transform_point(wp.transform_inverse(TABLE_POSE), wp.vec3(*position))
                error = np.linalg.norm(np.asarray(position_operational)[:2] - [x, y])
                measured_force = float(np.mean(samples))
                print(
                    f"Step {step}: XY error {error:.4f} m, press force {measured_force:.2f} N (target {press_force:.1f} N)"
                )
                assert error < 0.02, "The tool did not reach the table-plane target."
                assert abs(measured_force - press_force) < 3.0, "The tool did not track the pressing force."
                samples.clear()
    if args.test:
        print("Operational-space position and force tracking passed.")
except Exception:
    traceback.print_exc()
    simulation_app.close(exit_code=1)
    raise
finally:
    simulation_app.close()
