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

"""Drive a Franka end effector to a target with Pink IK and an OpenGL viewport."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import pinocchio as pin
import warp as wp
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.robot_motion.pink import (
    PinkIKController,
    PinkRobot,
    load_pink_supported_robot,
)
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, SimulationView, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

RATE = RationalRate(60)
CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"

ROBOT_PATH = "/World/Franka"
TARGET_PATH = "/World/Target"
TOOL_FRAME = "panda_hand"
TARGET_POSITION = np.asarray([0.45, 0.0, 0.55], dtype=np.float32)
# Native state orientations use xyzw. Point the fingers down with a relaxed wrist.
TARGET_ORIENTATION = np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
HAND_TO_FINGERTIP = np.asarray([0.0, 0.0, 0.1034], dtype=np.float32)
TARGET_MARKER_SIZE = 0.025
TARGET_ANGULAR_SPEED = 0.8
TARGET_X_AMPLITUDE = 0.06
TARGET_Y_AMPLITUDE = 0.14
TARGET_Z_AMPLITUDE = 0.06
TIME_STEP = 1.0 / RATE.hz
STEP_COUNT = 360
DEFAULT_JOINT_POSITIONS = {
    # This configuration places the fingertips at the first target pose.
    "panda_joint1": 0.0,
    "panda_joint2": -0.308925,
    "panda_joint3": 0.0,
    "panda_joint4": -1.830545,
    "panda_joint5": 0.0,
    "panda_joint6": 1.521620,
    "panda_joint7": 0.785398,
    "panda_finger_joint1": 0.035,
    "panda_finger_joint2": 0.035,
}

_ASSET_ROOT = get_asset_root_path()
FRANKA_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda")


def _author_stage(context: LocalContext) -> None:
    """Author the Franka scene.

    Args:
        context: Local context in its authoring phase.
    """
    stage = Stage(context)
    stage.define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=2.2, colors=[[0.22, 0.24, 0.28]]).set_local_poses(
        translations=[0.3, 0.0, 0.0]
    )
    Cube.define(context, TARGET_PATH, sizes=TARGET_MARKER_SIZE, colors=[[0.85, 0.12, 0.08]]).set_local_poses(
        translations=TARGET_POSITION.tolist()
    )
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")

    light = DistantLight.define(context, "/World/KeyLight")
    light.set_intensities([[3500.0]])
    light.set_colors([[1.0, 0.93, 0.82]])
    # CameraSensor also defines its RenderProduct with an LdrColor output.
    camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([1280, 720])
    # Match the sibling Franka example's 60-degree horizontal field of view.
    camera.get_cameras().set_fields_of_view([60.0])
    stage.add_reference(FRANKA_USD, ROBOT_PATH)


def _compute_moving_target(simulation_time: float) -> np.ndarray:
    """Compute the slowly moving viewport target position.

    Args:
        simulation_time: Elapsed simulation time in seconds.

    Returns:
        World-space target position.
    """
    phase = TARGET_ANGULAR_SPEED * simulation_time
    offset = np.asarray(
        [
            TARGET_X_AMPLITUDE * (np.cos(phase) - 1.0),
            TARGET_Y_AMPLITUDE * np.sin(phase),
            TARGET_Z_AMPLITUDE * np.sin(0.5 * phase),
        ],
        dtype=np.float32,
    )
    return TARGET_POSITION + offset


def _set_natural_robot_pose(robot: Articulation) -> None:
    """Place Franka at the first target pose before starting Pink.

    Args:
        robot: Simulated Franka articulation.
    """
    positions = np.asarray([[DEFAULT_JOINT_POSITIONS.get(name, 0.0) for name in robot.dof_names]], dtype=np.float32)
    robot.set_dof_positions(positions)
    robot.set_dof_position_targets(positions)
    robot.set_dof_velocities(np.zeros_like(positions))
    robot.set_dof_velocity_targets(np.zeros_like(positions))


def _command_robot(
    robot: Articulation,
    controller: PinkIKController,
    setpoint: mg.RobotState,
    simulation_time: float,
) -> None:
    """Apply Pink joint commands before the next physics activation.

    Args:
        robot: Simulated articulation receiving joint targets.
        controller: Pink controller producing the desired joint state.
        setpoint: Requested task-space target.
        simulation_time: Current simulation time in seconds.

    Raises:
        RuntimeError: The controller produces no joint position targets.
    """
    # Close the loop on the latest physics state on every step.
    desired_state = controller.forward(
        estimated_state=controller.robot_spec.joint_state(
            positions=robot.get_dof_positions(), velocities=robot.get_dof_velocities(), as_robot_state=True
        ),
        setpoint_state=setpoint,
        t=simulation_time,
    )
    if desired_state is None or desired_state.joints is None or desired_state.joints.positions is None:
        raise RuntimeError("PinkIKController did not produce joint position targets.")
    position_targets = robot.get_dof_positions().numpy().copy()
    position_targets[:, desired_state.joints.position_indices.numpy()] = desired_state.joints.positions.numpy()
    robot.set_dof_position_targets(position_targets)
    velocity_targets = robot.get_dof_velocities().numpy().copy()
    velocity_targets[:, desired_state.joints.velocity_indices.numpy()] = desired_state.joints.velocities.numpy()
    robot.set_dof_velocity_targets(velocity_targets)
    # Feed forward gravity loads so incremental IK commands can hold the target pose.
    robot.set_dof_efforts(robot.get_dof_gravity_compensation_forces())


def _report_result(
    robot: Articulation,
    robot_config: PinkRobot,
    target_position: np.ndarray,
) -> float:
    """Report the measured fingertip-position error.

    Args:
        robot: Simulated Franka articulation.
        robot_config: Pink robot model used to compute measured forward kinematics.
        target_position: Requested world-space fingertip position.

    Returns:
        Euclidean fingertip-position error in meters.
    """
    positions = dict(zip(robot.dof_names, robot.get_dof_positions().numpy()[0], strict=True))
    q = robot_config.q0.copy()
    # Franka's model contains one scalar configuration value per controlled joint.
    for name in robot_config.controlled_joint_names:
        joint = robot_config.model.joints[robot_config.model.getJointId(name)]
        q[joint.idx_q] = positions[name]
    pin.framesForwardKinematics(robot_config.model, robot_config.data, q)
    hand_pose = robot_config.data.oMf[robot_config.model.getFrameId(TOOL_FRAME)]
    measured_position = hand_pose.translation + hand_pose.rotation @ HAND_TO_FINGERTIP
    position_error = float(np.linalg.norm(measured_position - target_position))
    print(f"Target fingertip position: {np.round(target_position, 4).tolist()} m.")
    print(f"Measured fingertip position: {np.round(measured_position, 4).tolist()} m.")
    print(f"Pink target error: {position_error:.3f} m.")
    return position_error


def _run(context: LocalContext, view: SimulationView, *, visible: bool) -> Iterator[None]:
    """Follow the moving target, or finish one bounded headless controller run.

    Args:
        context: Finalized scene context used by the physics clients.
        view: Activation-scoped view for publishing the moving marker.
        visible: Whether to continue the interactive task until the viewer closes.

    Yields:
        Control to the next physics and rendering activation.

    Raises:
        RuntimeError: The Pink controller fails to reset from the measured state.
    """
    # Publish the first target pose before allowing the target to move.
    robot = Articulation(context, ROBOT_PATH)
    _set_natural_robot_pose(robot)
    # Time zero publishes the initialized state; integration starts on the next activation.
    yield
    robot_joint_space = list(robot.dof_names)
    # The fixed robot base is at the world origin, so model and world frames coincide.
    robot_config = load_pink_supported_robot("franka")
    robot_site_space = [TOOL_FRAME]
    robot_spec = mg.RobotSpec(joint_space=robot_joint_space, site_space=robot_site_space)
    controller = PinkIKController(
        pink_robot=robot_config,
        robot_spec=robot_spec,
        tool_frame=TOOL_FRAME,
        position_cost=5.0,
        orientation_cost=0.05,
        posture_cost=5e-3,
        solver="osqp",
        dt=TIME_STEP,
    )
    reset_state = controller.robot_spec.joint_state(
        positions=robot.get_dof_positions(), velocities=robot.get_dof_velocities(), as_robot_state=True
    )
    if not controller.reset(estimated_state=reset_state, t=0.0):
        raise RuntimeError("PinkIKController failed to reset from the measured Franka state.")

    target_matrix = np.eye(4)
    step = 0
    while visible or step < STEP_COUNT:
        current_target = _compute_moving_target(step * TIME_STEP) if visible else TARGET_POSITION
        hand_position = current_target - pin.Quaternion(TARGET_ORIENTATION).matrix() @ HAND_TO_FINGERTIP
        setpoint = robot_spec.spatial_state(
            positions=wp.array([hand_position], dtype=wp.float32, device="cpu"),
            orientations=wp.array([TARGET_ORIENTATION], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        if visible:
            # The marker is directly under the identity World transform. Publish its pose with this activation.
            target_matrix[3, :3] = current_target
            view.write(TARGET_PATH, "omni:xform", target_matrix.reshape(1, 16))
        _command_robot(robot, controller, setpoint, step * TIME_STEP)
        yield
        step += 1
        if step == STEP_COUNT:
            _report_result(robot, robot_config, current_target)


def main(*, visible: bool = True) -> None:
    """Run the example with explicitly scheduled control, physics and rendering.

    Args:
        visible: Whether to open Electron; headless runs finish after the task completes.
    """
    physics_config = PhysicsConfig()
    physics_config.rate = RATE
    # Headless checks need sampled images, not a desktop stream.
    render_rate = RATE if visible else RationalRate(2)
    render_config = RendererConfig()
    render_config.provider_config = GlConfig()
    render_config.render_products = [PRODUCT_PATH]
    render_config.rate = render_rate
    render_config.gpu_presentation = visible
    render_config.cpu_readback = not visible

    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        _author_stage(context)
        context.finalize()

        renderer = make_renderer(render_config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda view: _run(context, view, visible=visible), rate=RATE)

        viewport = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(1.55, -1.15, 1.1), target=(0.3, 0.0, 0.45)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Pink IK Follow Target",
                desktop=visible,
                rate=render_rate,
                clicks=False,
                layout_editing=False,
            ),
        )
        cleanup.enter_context(viewer)

        simulation.attach_participant("viewer_control", viewer.control, position=1)
        simulation.attach_participant("control", control, position=2)
        simulation.attach_participant("physics", make_physics(physics_config), position=3)
        simulation.attach_participant("renderer", renderer, position=4)

        # Run time zero to publish the initialized articulation before the first display frame.
        clock = FrameClock(RATE, realtime=visible)
        simulation.step(clock.next_interval_ns())
        # Physics applied the natural pose at time zero, so the gravity compensation is computed for it. The run is
        # held, so physics applies these efforts before its first integrating step.
        robot = Articulation(context, ROBOT_PATH)
        robot.set_dof_efforts(robot.get_dof_gravity_compensation_forces())
        # Physics holds that pose while Electron opens; target tracking waits for display readiness.
        if visible:
            viewer.wait_until_ready(simulation, suspend=("control",))

        while viewer.alive and not control.done:
            simulation.step(clock.next_interval_ns())


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
