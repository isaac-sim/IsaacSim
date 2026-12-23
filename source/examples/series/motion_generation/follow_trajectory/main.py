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

"""Move a Franka articulation back and forth along a joint-space trajectory."""

from __future__ import annotations

import argparse
import math
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack
from itertools import count

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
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
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport

RATE = RationalRate(60)
_CAMERA_PATH = "/Viewer/Camera"
_PRODUCT_PATH = f"{_CAMERA_PATH}/RenderProduct"

_TRAJECTORY_COMPLETED = mg.SignalKey("trajectory_completed", wp.bool)
_ROBOT_PATH = "/World/Franka"
_ASSET_ROOT = get_asset_root_path()
_FRANKA_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda")
_ARM_JOINTS = tuple(f"panda_joint{index}" for index in range(1, 8))
_FINGER_JOINTS = ("panda_finger_joint1", "panda_finger_joint2")
_POSE_A = (0.012, -0.568, 0.0, -2.811, 0.0, 3.037, 0.741)
_POSE_B = (0.330, 0.114, 0.314, -2.291, -0.168, 3.022, 0.741)
_FINGER_POSITION = 0.04
_PHYSICS_DT = 1.0 / RATE.hz


def _author_stage(context: LocalContext) -> None:
    """Author the Franka scene.

    Args:
        context: Local context in its authoring phase.
    """
    stage = Stage(context)
    stage.define_prim("/World")
    ground = GroundPlane.define(context, "/World/Ground", sizes=2.2, colors=[[0.22, 0.24, 0.28]])
    ground.set_local_poses(translations=[0.25, 0.15, 0.0])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_enabled_gpu_dynamics(False)
    scene.set_broadphase_types("MBP")

    light = DistantLight.define(context, "/World/KeyLight")
    light.set_intensities([[3500.0]])
    light.set_colors([[1.0, 0.93, 0.82]])
    # `CameraSensor.define` also defines the camera's RenderProduct, with an LdrColor output, at _PRODUCT_PATH.
    camera = CameraSensor.define(context, _CAMERA_PATH, provider=RENDERER_ID)
    camera.get_render_products().set_resolutions([1280, 720])
    # A wide field of view, so the scene fits in view from the navigation eye.
    camera.get_cameras().set_fields_of_view([60.0])
    stage.add_reference(_FRANKA_USD, _ROBOT_PATH)


# <start-joint-pose-snippet>
def _make_joint_pose(dof_names: list[str], arm_positions: tuple[float, ...]) -> np.ndarray:
    """Build one named Franka pose in articulation order.

    Args:
        dof_names: Ordered degree-of-freedom names.
        arm_positions: Positions for the seven arm joints.

    Returns:
        Joint positions in articulation order.

    Raises:
        RuntimeError: The articulation lacks any of the arm joints.
    """
    expected_names = (*_ARM_JOINTS, *_FINGER_JOINTS)
    missing = [name for name in expected_names if name not in dof_names]
    if missing:
        raise RuntimeError(f"Franka articulation is missing joints: {', '.join(missing)}")
    positions_by_name = dict(zip(_ARM_JOINTS, arm_positions, strict=True))
    positions_by_name.update(dict.fromkeys(_FINGER_JOINTS, _FINGER_POSITION))
    return np.asarray([positions_by_name[name] for name in dof_names], dtype=np.float32)


# <end-joint-pose-snippet>


# <start-plan-trajectory-snippet>
def _make_trajectory(pose_a: np.ndarray, pose_b: np.ndarray, dof_names: list[str]) -> mg.Trajectory:
    """Time-parameterize a two-pose Franka round trip.

    Args:
        pose_a: Starting joint pose.
        pose_b: Opposite joint pose.
        dof_names: Ordered degree-of-freedom names.

    Returns:
        Minimal-time trajectory from pose A to pose B and back.
    """
    maximum_velocities = np.asarray([0.55 if name in _ARM_JOINTS else 0.08 for name in dof_names], dtype=np.float32)
    maximum_accelerations = np.asarray([1.2 if name in _ARM_JOINTS else 0.20 for name in dof_names], dtype=np.float32)
    waypoints = np.asarray([pose_a, pose_b, pose_a], dtype=np.float32)
    # The follower consumes CPU robot state, so do not inherit Warp's CUDA default on GPU workers.
    path = mg.Path(wp.array(waypoints, dtype=wp.float32, device="cpu"))
    return path.to_minimal_time_joint_trajectory(
        max_velocities=maximum_velocities,
        max_accelerations=maximum_accelerations,
        robot_spec=mg.RobotSpec(joint_space=dof_names, signals=[_TRAJECTORY_COMPLETED]),
        active_joints=dof_names,
    )


# <end-plan-trajectory-snippet>


def _run(context: LocalContext, *, visible: bool) -> Iterator[None]:
    """Yield after each trajectory command so physics can advance before the next sample.

    Args:
        context: Finalized scene context used by the physics clients.
        visible: Whether to continue the interactive task until the viewer closes.

    Yields:
        Control to the next physics and rendering activation.

    Raises:
        RuntimeError: The articulation is not found, or the follower rejects, restarts without, or returns no joint
            command for the trajectory.
    """
    articulation = Articulation(context, _ROBOT_PATH)
    if len(articulation.paths) != 1:
        raise RuntimeError(f"The Franka articulation was not found at {_ROBOT_PATH}.")

    dof_names = list(articulation.dof_names)
    pose_a = _make_joint_pose(dof_names, _POSE_A)
    pose_b = _make_joint_pose(dof_names, _POSE_B)
    trajectory = _make_trajectory(pose_a, pose_b, dof_names)

    articulation.set_dof_positions(pose_a.reshape(1, -1))
    articulation.set_dof_position_targets(pose_a.reshape(1, -1))
    # Time zero publishes the initialized state; integration starts on the next activation.
    yield

    follower = mg.TrajectoryFollower(trajectory.robot_spec, completion_signal=_TRAJECTORY_COMPLETED)
    completed_cycles = 0
    print(f"Following a {trajectory.duration:.2f} second Franka round-trip trajectory.")
    # <start-follow-trajectory-snippet>
    endpoint_step = math.ceil(trajectory.duration / _PHYSICS_DT)
    while True:
        follower.set_trajectory(trajectory)
        if not follower.reset(t=0.0):
            raise RuntimeError("TrajectoryFollower rejected the Franka trajectory.")
        for trajectory_step in count():
            simulation_time = trajectory.duration if trajectory_step == endpoint_step else trajectory_step * _PHYSICS_DT
            desired = follower.forward(t=simulation_time)
            if desired is None:
                raise RuntimeError("TrajectoryFollower failed to sample the Franka trajectory.")
            if desired.signals[_TRAJECTORY_COMPLETED].numpy()[0]:
                break
            if desired.joints is None or desired.joints.positions is None:
                raise RuntimeError("TrajectoryFollower returned no Franka joint command.")
            joints = desired.joints
            articulation.set_dof_position_targets(joints.positions, dof_indices=joints.position_indices)
            articulation.set_dof_velocity_targets(joints.velocities, dof_indices=joints.velocity_indices)
            # The arm drives' gains alone let gravity hold the arm below the trajectory, so the commanded joints
            # also apply the efforts that cancel gravity in the measured configuration.
            gravity_efforts = articulation.get_dof_gravity_compensation_forces(dof_indices=joints.position_indices)
            articulation.set_dof_efforts(gravity_efforts, dof_indices=joints.position_indices)
            yield
        completed_cycles += 1
        print(f"Completed Franka trajectory cycle {completed_cycles}.")
        if not visible:
            return
    # <end-follow-trajectory-snippet>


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
    render_config.render_products = [_PRODUCT_PATH]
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
            RenderProductSource(context, _PRODUCT_PATH),
            navigation=CameraNavigation(path=_CAMERA_PATH, eye=(2.0, -1.6, 1.25), target=(0.3, 0.15, 0.45)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Franka Motion Generation Trajectory",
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


if __name__ == "__main__":
    try:
        argparse.ArgumentParser(description=__doc__).parse_args()
        main()
    except KeyboardInterrupt:
        pass
