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

"""Drive the NVIDIA Kaya robot with the holonomic-drive controller and an OpenGL viewport."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.client.prims import Xform
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.robot_motion import controllers
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

RATE = RationalRate(60)
CAMERA_PATH = "/Viewer/Camera"
PRODUCT_PATH = f"{CAMERA_PATH}/RenderProduct"

ROBOT_PATH = "/kaya"
WHEEL_JOINTS = ["axle_0_joint", "axle_1_joint", "axle_2_joint"]
COMMAND = (0.20, 0.10, 0.50)
STEP_COUNT = 180

# Controller geometry authored in the versioned NVIDIA Kaya asset below.
# Geometry matches the Isaac 6.1 and 6.2 Kaya assets. Recheck it when changing asset versions or mirrors.
WHEEL_RADIUS = 0.04
WHEEL_POSITIONS = [
    [-0.09804319, 0.00063677, -0.05050102],
    [0.04934748, -0.08452497, -0.05050102],
    [0.04952906, 0.08569367, -0.05050102],
]
WHEEL_ORIENTATIONS = [
    [0.0, 0.0, 1.0, -0.00000005],
    [0.0, 0.0, -0.4999977, 0.8660267],
    [0.0, 0.0, 0.50000423, 0.86602294],
]
MECANUM_ANGLE = 90.0

_ASSET_ROOT = get_asset_root_path()
KAYA_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots_Multiphysics/NVIDIA/Kaya/kaya.usda")


def _author_stage(context: LocalContext) -> None:
    """Author the NVIDIA Kaya environment and its robot reference.

    Args:
        context: Local context in its authoring phase.
    """
    stage = Stage(context)
    stage.define_prim("/World")
    Xform.define(context, ROBOT_PATH).set_world_poses(positions=[0.0, 0.0, 0.02])

    GroundPlane.define(context, "/World/Ground", sizes=4.0, colors=[[0.22, 0.24, 0.28]])

    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")

    light = DistantLight.define(context, "/World/KeyLight")
    light.set_intensities([[3500.0]])
    light.set_colors([[1.0, 0.93, 0.82]])
    # `CameraSensor.define` also defines the camera's RenderProduct, with an LdrColor output, at PRODUCT_PATH.
    camera = CameraSensor.define(context, CAMERA_PATH, provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([1280, 720])
    # A wide field of view, so the scene fits in view from the navigation eye.
    camera.get_cameras().set_fields_of_view([60.0])
    stage.add_reference(KAYA_USD, ROBOT_PATH)


def _report_result(
    robot: Articulation, initial_position: np.ndarray, wheel_indices: np.ndarray, wheel_velocities: np.ndarray
) -> tuple[np.ndarray, float]:
    """Report the completed controller run.

    Args:
        robot: Simulated NVIDIA Kaya articulation.
        initial_position: Robot position before the controller run.
        wheel_indices: Articulation indices of the controlled wheels.
        wheel_velocities: Commanded wheel speeds in radians per second.

    Returns:
        Measured wheel velocities and planar distance traveled in meters.
    """
    measured_wheel_velocities = robot.get_dof_velocities().numpy()[0][wheel_indices]
    final_position = robot.get_world_poses()[0].numpy()[0]
    displacement = final_position[:2] - initial_position[:2]
    distance = float(np.linalg.norm(displacement))
    print(f"Body command: {list(COMMAND)} [forward speed (m/s), lateral speed (m/s), yaw rate (rad/s)].")
    print(f"Wheel angular velocities: {np.round(wheel_velocities, 3).tolist()} rad/s.")
    print(f"Measured wheel velocities: {np.round(measured_wheel_velocities, 3).tolist()} rad/s.")
    print(f"Robot planar displacement: {distance:.3f} m.")
    return measured_wheel_velocities, distance


def _run(context: LocalContext, *, visible: bool) -> Iterator[None]:
    """Command the wheels, then report the measured motion after the scheduled run.

    Args:
        context: Finalized scene context used by the physics clients.
        visible: Whether to continue the interactive task until the viewer closes.

    Yields:
        Control to the next physics and rendering activation.

    Raises:
        RuntimeError: The controller produces no wheel velocity targets or orders the wheels unexpectedly.
    """
    # The control-point velocities use the body frame: forward along +X, lateral along +Y, yaw around +Z.
    robot = Articulation(context, ROBOT_PATH)
    robot_spec = mg.RobotSpec(joint_space=list(robot.dof_names), site_space=["control_point"])
    setpoint = robot_spec.spatial_state(
        linear_velocities=wp.array([[COMMAND[0], COMMAND[1], 0.0]], dtype=wp.float32, device="cpu"),
        angular_velocities=wp.array([[0.0, 0.0, COMMAND[2]]], dtype=wp.float32, device="cpu"),
        as_robot_state=True,
    )
    # Configure the controller from the NVIDIA Kaya wheel geometry and joint names.
    controller = controllers.HolonomicController(
        robot_spec=robot_spec,
        wheel_joint_names=WHEEL_JOINTS,
        wheel_radius=WHEEL_RADIUS,
        wheel_positions=WHEEL_POSITIONS,
        wheel_orientations=WHEEL_ORIENTATIONS,
        mecanum_angles=MECANUM_ANGLE,
        max_linear_speed=0.6,
        max_angular_speed=3.0,
        device="cpu",
    )
    controller.reset(t=0.0)

    # Convert the desired planar body velocity into named wheel-velocity targets.
    desired_state = controller.forward(setpoint_state=setpoint, t=0.0)
    if desired_state is None or desired_state.joints is None or desired_state.joints.velocities is None:
        raise RuntimeError("HolonomicController did not produce wheel velocity targets.")
    if desired_state.joints.velocity_names != WHEEL_JOINTS:
        raise RuntimeError(f"Unexpected wheel command order: {desired_state.joints.velocity_names}")

    wheel_velocities = desired_state.joints.velocities.numpy()
    wheel_indices = desired_state.joints.velocity_indices.numpy()
    robot.set_dof_velocity_targets(desired_state.joints.velocities, dof_indices=desired_state.joints.velocity_indices)
    initial_position = robot.get_world_poses()[0].numpy()[0]

    # Time zero publishes the initialized state; integration starts on the next activation.
    yield
    for _ in range(STEP_COUNT):
        yield
    _report_result(robot, initial_position, wheel_indices, wheel_velocities)
    while visible:
        yield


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
        simulation = make_simulation(context.stage_id, startup_timeout_ns=420_000_000_000)
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda _: _run(context, visible=visible), rate=RATE)

        viewport = Viewport(
            RenderProductSource(context, PRODUCT_PATH),
            # The constant body-frame command drives a circle about 1.1 m across; frame all of it.
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(-1.55, -0.86, 0.66), target=(-0.24, 0.48, 0.12)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Holonomic Drive Controller",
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

        # Keep the initial scene still while Electron opens.
        if visible:
            viewer.wait_until_ready(simulation, suspend=("control", "physics"))

        clock = FrameClock(RATE, realtime=visible)
        while viewer.alive and not control.done:
            simulation.step(clock.next_interval_ns())

        # Leave completed scenes available for camera navigation.
        if visible:
            viewer.hold_until_closed(simulation, suspend=("control", "physics"))


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
