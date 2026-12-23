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

"""Drive the Clearpath DD100 with the differential-drive controller and an OpenGL viewport."""

from __future__ import annotations

import argparse
import math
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

ROBOT_PATH = "/dd100"
ARTICULATION_PATH = f"{ROBOT_PATH}/Geometry/base_link/chassis_link"
LEFT_WHEEL_JOINT = "front_left_wheel_joint"
RIGHT_WHEEL_JOINT = "front_right_wheel_joint"
# Geometry from the DD100 wheel colliders and joint anchors.
WHEEL_RADIUS = 0.049  # meters
WHEEL_BASE = 0.4523232  # meters between the wheels

# The commanded motion: drive forward while turning, for STEP_COUNT physics steps.
LINEAR_SPEED = 0.15  # meters per second
YAW_RATE = 1.0  # radians per second
STEP_COUNT = 420

_ASSET_ROOT = get_asset_root_path()
DD100_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots/Clearpath/DD100/dd100.usda")


def _author_stage(context: LocalContext) -> None:
    """Author the DD100 environment.

    Args:
        context: Local context in its authoring phase.
    """
    stage = Stage(context)
    stage.define_prim("/World")
    # The wheel colliders extend 0.0145 m below the asset origin; start just above the ground.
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
    stage.add_reference(DD100_USD, ROBOT_PATH, variants={"Physics": "physics", "Sensors": "Disabled"})


def _report_result(
    robot: Articulation, initial_position: np.ndarray, commanded_left: float, commanded_right: float
) -> float:
    """Report the completed controller run.

    Args:
        robot: Simulated DD100 articulation.
        initial_position: Robot position before the controller run.
        commanded_left: Commanded left-wheel speed in radians per second.
        commanded_right: Commanded right-wheel speed in radians per second.

    Returns:
        Straight-line displacement in the ground plane, in meters.
    """
    final_position = robot.get_world_poses()[0].numpy()[0]
    measured_wheel_velocities = dict(zip(robot.dof_names, robot.get_dof_velocities().numpy()[0], strict=True))
    displacement = final_position[:2] - initial_position[:2]
    distance = math.hypot(float(displacement[0]), float(displacement[1]))
    print(f"Wheel angular velocities: left={commanded_left:.3f}, right={commanded_right:.3f} rad/s.")
    print(
        f"Measured wheel velocities: left={measured_wheel_velocities[LEFT_WHEEL_JOINT]:.3f}, "
        f"right={measured_wheel_velocities[RIGHT_WHEEL_JOINT]:.3f} rad/s."
    )
    print(f"Robot planar displacement: {distance:.3f} m.")
    print(f"Robot displacement along Y: {displacement[1]:.3f} m.")
    return distance


def _run(context: LocalContext, *, visible: bool) -> Iterator[None]:
    """Command the wheels, then report the measured motion after the scheduled run.

    Args:
        context: Finalized scene context used by the physics clients.
        visible: Whether to keep driving until the viewer closes.

    Yields:
        Control to the next physics and rendering activation.

    Raises:
        RuntimeError: The controller produces no wheel velocity targets.
    """
    # [start-drive-command]
    # The control-point velocities use the body frame: forward along +X, yaw around +Z.
    robot = Articulation(context, ROBOT_PATH)
    robot_spec = mg.RobotSpec(joint_space=list(robot.dof_names), site_space=["control_point"])
    setpoint = robot_spec.spatial_state(
        linear_velocities=wp.array([[LINEAR_SPEED, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
        angular_velocities=wp.array([[0.0, 0.0, YAW_RATE]], dtype=wp.float32, device="cpu"),
        as_robot_state=True,
    )
    # [end-drive-command]

    # [start-controller-configure]
    # Configure the controller from the DD100 wheel geometry and joint names.
    robot = Articulation(context, ARTICULATION_PATH)
    controller = controllers.DifferentialDriveController(
        robot_spec=robot_spec,
        left_wheel_joint=LEFT_WHEEL_JOINT,
        right_wheel_joint=RIGHT_WHEEL_JOINT,
        wheel_radius=WHEEL_RADIUS,
        wheel_base=WHEEL_BASE,
        device="cpu",
    )

    # Turn the desired body velocity into named wheel-velocity targets, then hand them to the physics engine.
    initial_position = robot.get_world_poses()[0].numpy()[0]
    # This controller is stateless; compute once because the articulation retains its velocity targets.
    desired_state = controller.forward(setpoint_state=setpoint, t=0.0)
    if desired_state is None or desired_state.joints is None or desired_state.joints.velocities is None:
        raise RuntimeError("DifferentialDriveController did not produce wheel velocity targets.")
    wheel_velocities = dict(
        zip(desired_state.joints.velocity_names, desired_state.joints.velocities.numpy(), strict=True)
    )
    robot.set_dof_velocity_targets(desired_state.joints.velocities, dof_indices=desired_state.joints.velocity_indices)

    # [end-controller-configure]

    # Time zero publishes the initialized state; integration starts on the next activation.
    yield
    # Report a headless turn halfway through the circle, before the robot returns to its starting point.
    steps = STEP_COUNT
    if not visible and abs(YAW_RATE) * STEP_COUNT >= math.pi * RATE.hz:
        steps = max(1, round(math.pi * RATE.hz / abs(YAW_RATE)))
    for _ in range(steps):
        yield
    _report_result(
        robot, initial_position, float(wheel_velocities[LEFT_WHEEL_JOINT]), float(wheel_velocities[RIGHT_WHEEL_JOINT])
    )
    # In a window the robot keeps driving until the viewer closes.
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
            navigation=CameraNavigation(path=CAMERA_PATH, eye=(-1.2, -1.4, 0.9), target=(0.1, 0.15, 0.1)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Differential Drive Controller",
                desktop=visible,
                rate=render_rate,
                clicks=False,
                layout_editing=False,
            ),
        )
        cleanup.enter_context(viewer)

        # Participants run in position order at every activation: the viewer reports input, the control
        # participant sets wheel targets, physics integrates them, then the renderer draws the result.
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Report displacement without opening a window.")
    try:
        main(visible=not parser.parse_args().headless)
    except KeyboardInterrupt:
        pass
