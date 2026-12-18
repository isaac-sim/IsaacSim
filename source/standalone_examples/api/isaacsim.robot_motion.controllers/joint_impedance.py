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

"""Control Franka joint positions with sliders and joint impedance.

Each slider sets an arm joint target in radians. The controller computes efforts
from measured positions and velocities, with gravity compensation enabled.

Usage:
    # <start-snippet-run>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/joint_impedance.py
    # <end-snippet-run>
    # <start-snippet-run-live>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/joint_impedance.py --live-stiffness
    # <end-snippet-run-live>
    ./python.sh standalone_examples/api/isaacsim.robot_motion.controllers/joint_impedance.py --test
"""

from __future__ import annotations

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--test", action="store_true", help="Run 300 steps headlessly.")
parser.add_argument(
    "--live-stiffness", action="store_true", help="Adjust joint stiffness using a live signal and slider."
)
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.test})

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import omni.ui as ui
import warp as wp
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.rendering_manager import ViewportManager
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot_motion.controllers import JointImpedanceController
from isaacsim.robot_motion.experimental.motion_generation import RobotSpec, SignalKey
from isaacsim.storage.native import get_assets_root_path
from pxr import Sdf, Usd, UsdPhysics

if not args.test:
    from isaacsim.gui.components.element_wrappers import ScrollingWindow
    from isaacsim.gui.components.ui_utils import combo_floatfield_slider_builder


def setup_scene(controlled_joint_names: list[str]) -> Articulation:
    """Load a Franka into a fresh PhysX scene and return its articulation."""  # noqa: D202 - Separate the tutorial comment from the docstring.

    # PhysX simulates the robot; the controller owns a separate internal dynamics model.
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

    # Relax the arm's physical velocity limits to explore unsaturated controller step responses.
    robot.set_dof_max_velocities(1000.0, dof_indices=robot.get_dof_indices(controlled_joint_names))

    # Add joint inertia to the simulated articulation.
    robot.set_dof_armatures(0.1)  # Authors `physxJoint:armature` before physics starts.

    # The internal dynamics model reads `newton:armature`. Set it to the same value
    # as the physics engine's armature (`physxJoint:armature` for PhysX here).
    stage = stage_utils.get_current_stage(backend="usd")
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Franka")):
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            prim.CreateAttribute("newton:armature", Sdf.ValueTypeNames.Float).Set(0.1)
    # <end-snippet-scene-settings>

    # <start-snippet-drives>
    # Disable built-in PD drives so they do not add efforts on top of the impedance controller commands.
    robot.set_dof_gains(stiffnesses=0.0, dampings=0.0, dof_indices=robot.get_dof_indices(controlled_joint_names))
    SimulationManager.setup_simulation(dt=1.0 / 60.0)
    # <end-snippet-drives>
    if not args.test:
        ViewportManager.set_camera_view(
            ViewportManager.get_camera(),
            eye=[2.0, 2.0, 1.5],
            target=[0.0, 0.0, 0.5],
        )
    return robot


# <start-snippet-initialize>
def initialize_robot(robot: Articulation, arm_indices: wp.array, pose: wp.array) -> None:
    """Start physics and initialize the arm at rest at its target pose."""  # noqa: D202 - Separate the tutorial comment from the docstring.

    # Position and velocity setters require physics tensors, created by `app_utils.play()`
    # and the first `simulation_app.update()`.
    app_utils.play()
    simulation_app.update()
    robot.set_dof_positions(pose, dof_indices=arm_indices)
    robot.set_dof_velocities(0.0)


# <end-snippet-initialize>


def setup_sliders(
    robot: Articulation,
    controlled_joint_names: list[str],
    pose: wp.array,
) -> tuple[ScrollingWindow, list[ui.AbstractValueModel]]:
    """Create joint position sliders and return the window and their value models."""  # noqa: D202 - Separate the tutorial comment from the docstring.

    # Use the asset's joint limits, in radians, as each slider's range.
    lower, upper = robot.get_dof_limits(dof_indices=robot.get_dof_indices(controlled_joint_names))
    joint_window = ScrollingWindow(
        title="Joint position targets (rad)",
        width=480,
        height=320,
        position_x=30,
        position_y=100,
    )
    position_models = []
    with joint_window.frame:
        with ui.VStack(spacing=5):
            for name, initial, minimum, maximum in zip(
                controlled_joint_names,
                pose.numpy(),
                lower.numpy()[0],
                upper.numpy()[0],
                strict=True,
            ):
                model, _ = combo_floatfield_slider_builder(
                    label=name,
                    default_val=float(initial),
                    min=float(minimum),
                    max=float(maximum),
                    step=0.01,
                )
                position_models.append(model)
    return joint_window, position_models


def setup_stiffness_slider() -> tuple[ui.Window, ui.AbstractValueModel]:
    """Create a stiffness slider shared by all seven arm joints."""
    window = ui.Window("Joint impedance stiffness", width=360, height=90, position_x=30, position_y=440)
    with window.frame:
        with ui.VStack(spacing=5):
            ui.Label("Joint stiffness (1/s²)")
            slider = ui.FloatSlider(min=10.0, max=300.0)
            slider.model.set_value(100.0)
    return window, slider.model


try:
    controlled_joint_names = [f"panda_joint{i}" for i in range(1, 8)]
    robot = setup_scene(controlled_joint_names)

    arm_indices = robot.get_dof_indices(controlled_joint_names)
    pose = wp.array([0.0, -0.5, 0.0, -2.0, 0.0, 1.5, 0.7], dtype=wp.float32, device="cpu")

    if args.live_stiffness:
        # <start-snippet-live-controller>
        # Define a signal with one stiffness value per arm joint. You choose its name.
        stiffness_signal = SignalKey("tracking_gain", wp.float32, (7,))

        # Declare the signal so it can be included in the robot state.
        spec = RobotSpec(joint_space=robot.dof_names, signals=[stiffness_signal])

        # Import the authored USD before starting physics. Read all joints, control only the arm.
        controller = JointImpedanceController.from_usd_stage(
            stage=stage_utils.get_current_stage(backend="usd"),
            prim_path="/World/Franka",
            robot_spec=spec,
            controlled_joint_names=controlled_joint_names,
            # Read stiffness from this signal on every forward step.
            stiffness=stiffness_signal,
            damping=20.0,
            device="cpu",
        )
        controller.reset(t=0.0)
        # <end-snippet-live-controller>
        stiffness_window, stiffness_model = setup_stiffness_slider()
    else:
        # <start-snippet-robot-spec>
        # The model needs measurements for every joint, including the uncontrolled fingers.
        spec = RobotSpec(joint_space=robot.dof_names)
        # <end-snippet-robot-spec>

        # <start-snippet-controller>
        # Import the authored USD before starting physics. Read all joints, control only the arm.
        controller = JointImpedanceController.from_usd_stage(
            stage=stage_utils.get_current_stage(backend="usd"),
            prim_path="/World/Franka",
            robot_spec=spec,
            controlled_joint_names=controlled_joint_names,
            stiffness=100.0,
            damping=20.0,
            device="cpu",
        )
        controller.reset(t=0.0)
        # <end-snippet-controller>

    initialize_robot(robot, arm_indices, pose)
    if not args.test:
        joint_window, position_models = setup_sliders(robot, controlled_joint_names, pose)

    step = 0
    while simulation_app.is_running() and (not args.test or step < 300):
        if args.test:
            target_positions = pose
        else:
            # <start-snippet-target-positions>
            # Sliders change the position setpoint, not the robot state.
            target_positions = wp.array(
                [model.get_value_as_float() for model in position_models],
                dtype=wp.float32,
                device="cpu",
            )
            # <end-snippet-target-positions>

        if args.live_stiffness:
            # <start-snippet-live-setpoint>
            # Supply the position target and current stiffness in the same state.
            target = spec.state(
                joints=spec.joint_state(names=controlled_joint_names, positions=target_positions),
                tracking_gain=wp.full((1, 7), stiffness_model.get_value_as_float(), dtype=wp.float32, device="cpu"),
            )
            # <end-snippet-live-setpoint>
        else:
            # <start-snippet-setpoint>
            # Pack the position setpoint into a `RobotState` for the controller to track.
            target = spec.joint_state(
                names=controlled_joint_names,
                positions=target_positions,
                as_robot_state=True,
            )
            # <end-snippet-setpoint>

        # <start-snippet-apply>
        # Feed back all measured joint positions and velocities in the articulation's joint order.
        measured = spec.joint_state(
            positions=robot.get_dof_positions(),
            velocities=robot.get_dof_velocities(),
            as_robot_state=True,
        )

        # Run the controller!
        desired = controller.forward(estimated_state=measured, setpoint_state=target, t=step / 60.0)
        if desired is None:
            raise RuntimeError("Joint impedance controller could not compute efforts.")

        # Apply only the controlled joints, matching returned efforts to simulator joints by name.
        robot.set_dof_efforts(
            desired.joints.efforts,
            dof_indices=robot.get_dof_indices(desired.joints.effort_names),
        )
        simulation_app.update()
        step += 1
        # <end-snippet-apply>
        if args.test and args.live_stiffness and step in (75, 175):
            stiffness_model.set_value(50.0 if step == 75 else 200.0)

    if args.test:
        error = np.max(np.abs(robot.get_dof_positions(dof_indices=arm_indices).numpy() - pose.numpy()))
        print(f"Maximum joint position error: {error:.4f} rad")
        assert np.isfinite(error) and error < 0.15, "The arm did not hold its target pose."
finally:
    simulation_app.close()
