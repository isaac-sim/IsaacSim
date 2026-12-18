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

"""Track a draggable target cube with a Franka and differential inverse kinematics.

Select ``/World/target`` and use the translate or rotate gizmo to change the tool goal.

Usage:
    # <start-snippet-run>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/differential_ik.py
    # <end-snippet-run>
    # <start-snippet-run-live>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/differential_ik.py --live-bandwidth
    # <end-snippet-run-live>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/differential_ik.py --test
"""

from __future__ import annotations

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="Track two target poses over 600 steps headlessly.")
parser.add_argument("--live-bandwidth", action="store_true", help="Adjust bandwidth using a live signal and slider.")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.test})

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.ui as ui
import omni.usd
import warp as wp
from isaacsim.core.experimental.objects import Cube
from isaacsim.core.experimental.prims import Articulation, XformPrim
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot_motion.controllers import DifferentialIKController
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SignalKey
from isaacsim.storage.native import get_assets_root_path

PHYSICS_DT = 1.0 / 60.0


def setup_scene() -> tuple[Articulation, Cube, XformPrim]:
    """Load the Franka, define its tool frame, and create a draggable visual target."""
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
    # <start-snippet-scene-settings>
    robot = Articulation("/World/Franka")

    # Added joint inertia improves PhysX drive tracking during rapid target changes.
    robot.set_dof_armatures(0.1)

    # Relax arm velocity limits so saturation does not dominate fast cube dragging.
    robot.set_dof_max_velocities(1000.0, dof_indices=robot.get_dof_indices([f"panda_joint{i}" for i in range(1, 8)]))
    # <end-snippet-scene-settings>

    # <start-snippet-tool-frame>
    # This ordinary `Xform` defines the tool center 10 cm along the hand's local Z axis.
    stage_utils.define_prim("/World/Franka/panda_hand/tool", "Xform")
    tool_frame = XformPrim(
        "/World/Franka/panda_hand/tool",
        translations=[0.0, 0.0, 0.1],
        reset_xform_op_properties=True,
    )
    # <end-snippet-tool-frame>

    # <start-snippet-target-cube>
    # A visual `Cube` supplies the desired world pose; it has no rigid-body or collision API.
    target_cube = Cube(
        paths="/World/target",
        sizes=0.04,
        positions=[0.5, 0.0, 0.6],
        orientations=[0.0, 1.0, 0.0, 0.0],
        colors=[1.0, 0.0, 0.0],
    )
    # <end-snippet-target-cube>

    # Keep the asset's joint drives enabled: they track the position and velocity targets.
    SimulationManager.setup_simulation(dt=PHYSICS_DT)
    if not args.test:
        ViewportManager.set_camera_view(
            ViewportManager.get_camera(),
            eye=[1.8, 1.4, 1.3],
            target=[0.3, 0.0, 0.5],
        )
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/World/target"], True)
    return robot, target_cube, tool_frame


def initialize_robot(robot: Articulation, controlled_joint_names: list[str]) -> wp.array:
    """Start physics, initialize the arm and its drives, and return the preferred joint pose."""
    app_utils.play()
    simulation_app.update()
    indices = robot.get_dof_indices(controlled_joint_names)
    pose = wp.array([0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.7], dtype=wp.float32, device="cpu")
    robot.set_dof_positions(pose, dof_indices=indices)
    robot.set_dof_velocities(0.0)
    robot.set_dof_position_targets(pose, dof_indices=indices)
    robot.set_dof_velocity_targets(0.0, dof_indices=indices)
    return pose


def setup_bandwidth_slider() -> tuple[ui.Window, ui.AbstractValueModel]:
    """Create a slider for the bandwidth applied to all seven arm joints."""
    window = ui.Window("Differential IK bandwidth", width=360, height=90)
    with window.frame:
        with ui.VStack(spacing=5):
            ui.Label("Bandwidth (1/s)")
            slider = ui.FloatSlider(min=1.0, max=20.0)
            slider.model.set_value(10.0)
    return window, slider.model


try:
    robot, target_cube, tool = setup_scene()

    if args.live_bandwidth:
        # <start-snippet-live-controller>
        # Define a signal with one bandwidth value per arm joint. You choose its name.
        bandwidth_signal = SignalKey("tracking_gain", wp.float32, (7,))

        # Declare the signal so it can be included in the robot state.
        spec = RobotSpec(joint_space=robot.dof_names, site_space=["tool"], signals=[bandwidth_signal])
        controlled_joint_names = [f"panda_joint{i}" for i in range(1, 8)]
        controller = DifferentialIKController.from_usd_stage(
            stage=stage_utils.get_current_stage(backend="usd"),
            prim_path="/World/Franka",
            tool_prim_path="/World/Franka/panda_hand/tool",
            robot_spec=spec,
            controlled_joint_names=controlled_joint_names,
            # Read bandwidth from this signal on each forward step.
            bandwidth=bandwidth_signal,
            damping=None,
            ik_method="adaptive_damping",
            adaptive_damping_min=3e-2,
            adaptive_damping_max=0.5,
            adaptive_damping_threshold=0.05,
            use_null_space_posture_control=True,
            null_space_stiffness=2.0,
            null_space_damping=0.05,
            device="cpu",
        )
        # <end-snippet-live-controller>
        bandwidth_window, bandwidth_model = setup_bandwidth_slider()
    else:
        # <start-snippet-robot-spec>
        # Measure every joint, including the fingers; command the named `tool` frame.
        spec = RobotSpec(joint_space=robot.dof_names, site_space=["tool"])
        # <end-snippet-robot-spec>

        # <start-snippet-controller>
        controlled_joint_names = [f"panda_joint{i}" for i in range(1, 8)]
        controller = DifferentialIKController.from_usd_stage(
            stage=stage_utils.get_current_stage(backend="usd"),
            prim_path="/World/Franka",
            tool_prim_path="/World/Franka/panda_hand/tool",
            robot_spec=spec,
            controlled_joint_names=controlled_joint_names,
            bandwidth=10.0,
            damping=None,
            ik_method="adaptive_damping",
            adaptive_damping_min=3e-2,
            adaptive_damping_max=0.5,
            adaptive_damping_threshold=0.05,
            use_null_space_posture_control=True,
            null_space_stiffness=2.0,
            null_space_damping=0.05,
            device="cpu",
        )
        # <end-snippet-controller>

    # <start-snippet-posture>
    # Keep the initial bent-arm pose as the persistent null-space posture target.
    pose = initialize_robot(robot, controlled_joint_names)
    posture = spec.joint_state(names=controlled_joint_names, positions=pose)
    # <end-snippet-posture>

    # <start-snippet-reset>
    # `reset()` initializes the clock and synchronizes the internal state to the robot.
    initial_state = spec.joint_state(
        positions=robot.get_dof_positions(),
        velocities=robot.get_dof_velocities(),
        as_robot_state=True,
    )
    previous_time = SimulationManager.get_simulation_time()
    if not controller.reset(estimated_state=initial_state, t=previous_time):
        raise RuntimeError("Differential IK controller could not reset.")
    # <end-snippet-reset>

    step = 0
    needs_reset = False
    while simulation_app.is_running() and (not args.test or step < 600):
        if not app_utils.is_playing():
            needs_reset = True
            simulation_app.update()
            continue

        if args.live_bandwidth:
            # <start-snippet-live-setpoint>
            # Read the cube's world pose each frame so viewport edits immediately change the goal.
            positions, orientations = target_cube.get_world_poses()
            target = spec.state(
                sites=spec.spatial_state(names=["tool"], positions=positions, orientations=orientations),
                joints=posture,
                tracking_gain=wp.full((1, 7), bandwidth_model.get_value_as_float(), dtype=wp.float32, device="cpu"),
            )
            # <end-snippet-live-setpoint>
        else:
            # <start-snippet-setpoint>
            # Read the cube's world pose each frame so viewport edits immediately change the goal.
            positions, orientations = target_cube.get_world_poses()
            target = spec.state(
                sites=spec.spatial_state(names=["tool"], positions=positions, orientations=orientations),
                joints=posture,
            )
            # <end-snippet-setpoint>

        # <start-snippet-apply>
        # Supply full measurements; controlled joints use internal state, while fingers stay measured.
        measured = spec.joint_state(
            positions=robot.get_dof_positions(),
            velocities=robot.get_dof_velocities(),
            as_robot_state=True,
        )
        current_time = SimulationManager.get_simulation_time()
        # Resynchronize after playback resumes or the simulation clock moves backward.
        if needs_reset or current_time < previous_time:
            if not controller.reset(estimated_state=measured, t=current_time):
                raise RuntimeError("Differential IK controller could not reset.")
            needs_reset = False
        desired = controller.forward(
            estimated_state=measured,
            setpoint_state=target,
            t=current_time,
        )
        if desired is None:
            raise RuntimeError("Differential IK controller could not compute joint targets.")
        previous_time = current_time

        # Apply both outputs to the articulation's drives, resolving joint indices by name.
        robot.set_dof_position_targets(
            desired.joints.positions,
            dof_indices=robot.get_dof_indices(desired.joints.position_names),
        )
        robot.set_dof_velocity_targets(
            desired.joints.velocities,
            dof_indices=robot.get_dof_indices(desired.joints.velocity_names),
        )
        simulation_app.update()
        # <end-snippet-apply>

        step += 1
        if args.test and args.live_bandwidth and step in (150, 450):
            bandwidth_model.set_value(6.0 if step == 150 else 12.0)
        if args.test and step in (300, 600):
            tool_positions, tool_orientations = tool.get_world_poses()
            goal_positions, goal_orientations = target_cube.get_world_poses()
            position_error = np.linalg.norm(tool_positions.numpy()[0] - goal_positions.numpy()[0])
            quaternion_dot = abs(np.dot(tool_orientations.numpy()[0], goal_orientations.numpy()[0]))
            orientation_error = 2.0 * np.arccos(np.clip(quaternion_dot, 0.0, 1.0))
            print(
                f"Step {step}: tool position error {position_error:.4f} m, orientation error {orientation_error:.4f} rad"
            )
            assert np.isfinite(position_error) and position_error < 0.02, "The tool did not reach the target position."
            assert (
                np.isfinite(orientation_error) and orientation_error < 0.1
            ), "The tool did not reach the target orientation."
            if step == 300:
                target_cube.set_world_poses(
                    positions=[0.5, 0.05, 0.6],
                    orientations=[0.0, np.cos(0.1), np.sin(0.1), 0.0],
                )
        if args.test and step == 600:
            print("Differential IK target tracking passed.")
finally:
    simulation_app.close()
