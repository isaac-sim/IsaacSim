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

"""Stack and unstack two physical cubes with Franka and cuMotion RMPflow."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.meshes import Mesh
from isaacsim.client.prims.physics import Articulation, ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.sensors.rendered import CameraSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
from isaacsim.rendering.manager import RendererConfig, make_renderer
from isaacsim.robot_motion.cumotion import CumotionWorldInterface, RmpFlowController, load_cumotion_supported_robot
from isaacsim.simulation import FrameClock, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CameraNavigation, RenderProductSource, Viewport
from state_machine import GuardInput, PickPlaceStateMachine

RATE = RationalRate(60)
_CAMERA_PATH = "/Viewer/Camera"
_PRODUCT_PATH = f"{_CAMERA_PATH}/RenderProduct"

_ROBOT_PATH = "/World/Franka"
# GroundPlane authors its collision geometry on this child, which cuMotion tracks.
_GROUND_COLLISION_PATH = "/World/Ground/Plane"
_BLOCK_PATHS = ("/World/Block0", "/World/Block1")
_SUPPORT_BLOCK, _MOVING_BLOCK = 0, 1
_ASSET_ROOT = get_asset_root_path()
_FRANKA_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda")
_TOOL_FRAME = "panda_hand"
_ROOT_LINK = "panda_link0"
_FINGER_JOINTS = ("panda_finger_joint1", "panda_finger_joint2")
_BLOCK_SIZE = 0.05
_INITIAL_BLOCK_POSITIONS = np.asarray(
    ((0.45, 0.32, _BLOCK_SIZE / 2.0), (0.45, 0.02, _BLOCK_SIZE / 2.0)), dtype=np.float32
)
_UNSTACK_DESTINATION = np.asarray((0.64, 0.34, _BLOCK_SIZE / 2.0))
_TRANSFERS = ("stack blue cube on orange cube", "unstack blue cube")
_HOME_POSITIONS = {
    "panda_joint1": 0.012,
    "panda_joint2": -0.568,
    "panda_joint3": 0.0,
    "panda_joint4": -2.811,
    "panda_joint5": 0.0,
    "panda_joint6": 3.037,
    "panda_joint7": 0.741,
    "panda_finger_joint1": 0.04,
    "panda_finger_joint2": 0.04,
}
# World-space XYZW grasp orientation and hand-local offset to the pinch center in meters.
_GRASP_ORIENTATION = np.asarray((1.0, 0.0, 0.0, 0.0))
_HAND_TO_GRASP_POSITION = np.asarray((0.0, 0.0, 0.1034))
_PHYSICS_DT = 1.0 / RATE.hz


def _rotate(vector: np.ndarray, orientation: np.ndarray) -> np.ndarray:
    """Rotate a vector by a normalized XYZW quaternion.

    Args:
        vector: Vector to rotate.
        orientation: Rotation quaternion in XYZW order.

    Returns:
        Rotated vector.
    """
    xyz = orientation[:3]
    return vector + 2.0 * (orientation[3] * np.cross(xyz, vector) + np.cross(xyz, np.cross(xyz, vector)))


def _link_pose(positions: np.ndarray, orientations: np.ndarray, index: int) -> tuple[np.ndarray, np.ndarray]:
    """Read one link pose as a position and normalized XYZW orientation.

    Args:
        positions: Measured link positions.
        orientations: Measured link orientations.
        index: Link index to read.

    Returns:
        World position and orientation of the requested link.
    """
    orientation = orientations[0, index].astype(np.float64, copy=True)
    orientation /= np.linalg.norm(orientation)
    return positions[0, index].astype(np.float64, copy=True), orientation


def _author_stage(context: LocalContext) -> str:
    """Author the scene and return the USDA text of the environment, without the robot.

    Args:
        context: Local context in its authoring phase.

    Returns:
        Flattened USDA text of the environment, for the planning stage that tracks obstacles.
    """
    stage = Stage(context)
    stage.define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=2.2).set_local_poses(translations=[0.25, 0.15, 0.0])
    Mesh(context, "/World/Ground/Mesh").set_attribute_values(
        "primvars:displayColor", np.asarray([[[0.22, 0.24, 0.28]]], dtype=np.float32)
    )
    for path, position, color in zip(
        _BLOCK_PATHS, _INITIAL_BLOCK_POSITIONS, ((0.95, 0.32, 0.05), (0.05, 0.65, 0.95)), strict=True
    ):
        cube = Cube.define(context, path, sizes=_BLOCK_SIZE)
        cube.set_local_poses(translations=position.tolist())
        cube.set_attribute_values("primvars:displayColor", np.asarray([[color]], dtype=np.float32))
        ColliderBody.apply(context, path)
        RigidBody.apply(context, path)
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
    environment_text = context.export_to_string()
    stage.add_reference(_FRANKA_USD, _ROBOT_PATH)
    return environment_text


def _run(context: LocalContext, planning_context: UsdContext) -> Iterator[None]:
    """Advance the pick/place state machine once per scheduled physics step.

    Args:
        context: Finalized scene context used by the physics clients.
        planning_context: OpenUSD context containing the planning obstacles.

    Yields:
        Control to the next physics and rendering activation.

    Raises:
        RuntimeError: The articulation does not match the expected names, the controller reset fails, or the
            controller commands cannot be combined.
    """
    articulation = Articulation(context, _ROBOT_PATH)
    blocks = RigidBody(context, list(_BLOCK_PATHS))
    dof_names = list(articulation.dof_names)
    link_names = list(articulation.link_names)
    try:
        finger_indices = [dof_names.index(name) for name in _FINGER_JOINTS]
        hand_link_index = link_names.index(_TOOL_FRAME)
        root_link_index = link_names.index(_ROOT_LINK)
        home = np.asarray([_HOME_POSITIONS[name] for name in dof_names], dtype=np.float32)
        arm_indices = [index for index, name in enumerate(dof_names) if name not in _FINGER_JOINTS]
    except (KeyError, ValueError) as error:
        raise RuntimeError("The Franka articulation does not match the expected joint/link names.") from error

    articulation.set_dof_positions(home.reshape(1, -1))
    articulation.set_dof_position_targets(home.reshape(1, -1))
    articulation.set_dof_velocities(np.zeros((1, len(dof_names)), dtype=np.float32))
    blocks.set_world_poses(
        positions=_INITIAL_BLOCK_POSITIONS.copy(),
        orientations=np.tile(np.asarray((0.0, 0.0, 0.0, 1.0), dtype=np.float32), (len(_BLOCK_PATHS), 1)),
    )
    blocks.set_velocities(
        linear_velocities=np.zeros((len(_BLOCK_PATHS), 3), dtype=np.float32),
        angular_velocities=np.zeros((len(_BLOCK_PATHS), 3), dtype=np.float32),
    )
    # Time zero publishes the initialized state; integration starts on the next activation.
    yield

    link_positions, link_orientations = articulation.get_link_world_poses()
    root_position, root_orientation = _link_pose(link_positions.numpy(), link_orientations.numpy(), root_link_index)
    world_interface = CumotionWorldInterface(device="cpu")
    world_interface.update_world_to_robot_root_transforms(
        (
            wp.array([root_position], dtype=wp.float32, device="cpu"),
            wp.array([root_orientation], dtype=wp.float32, device="cpu"),
        )
    )
    world_binding = mg.WorldBinding(
        planning_context,
        world_interface=world_interface,
        obstacle_strategy=mg.ObstacleStrategy(planning_context),
        tracked_prims=[_GROUND_COLLISION_PATH],
        tracked_collision_api=mg.TrackableApi.PHYSICS_COLLISION,
    )
    world_binding.initialize()
    world_binding.synchronize_transforms()

    robot = load_cumotion_supported_robot("franka")
    site_space = list(robot.robot_description.tool_frame_names())
    robot_spec = mg.RobotSpec(joint_space=dof_names, site_space=site_space)
    controller = RmpFlowController(
        cumotion_robot=robot,
        cumotion_world_interface=world_interface,
        robot_spec=robot_spec,
        tool_frame=_TOOL_FRAME,
    )
    finger_states = {}
    for closed, position in ((False, 0.04), (True, 0.0)):
        finger_states[closed] = robot_spec.joint_state(
            names=list(_FINGER_JOINTS),
            positions=wp.array([position, position], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )

    fsm = PickPlaceStateMachine()
    simulation_time = 0.0
    for transfer_index, description in enumerate(_TRANSFERS):
        block_positions = blocks.get_world_poses()[0].numpy().astype(np.float64, copy=True)
        pick_position = block_positions[_MOVING_BLOCK]
        if transfer_index == 0:
            place_position = block_positions[_SUPPORT_BLOCK].copy()
            place_position[2] += _BLOCK_SIZE
        else:
            place_position = _UNSTACK_DESTINATION.copy()
        fsm.reset(
            transfer_index=transfer_index,
            pick_position=pick_position,
            place_position=place_position,
            time=simulation_time,
        )
        controller_phase = None
        hand_target = np.asarray(fsm.target_position) - _rotate(_HAND_TO_GRASP_POSITION, _GRASP_ORIENTATION)
        print(f"Transfer {transfer_index + 1} ({description}): {fsm.phase}")

        while not fsm.is_done:
            # <start-pick-place-step-snippet>
            joint_positions = articulation.get_dof_positions().numpy()[0]
            link_positions, link_orientations = articulation.get_link_world_poses()
            link_positions, link_orientations = link_positions.numpy(), link_orientations.numpy()
            hand_position, hand_orientation = _link_pose(link_positions, link_orientations, hand_link_index)
            block_positions = blocks.get_world_poses()[0].numpy().astype(np.float64, copy=True)
            block_linear_velocities, block_angular_velocities = blocks.get_velocities()
            moving_position = block_positions[_MOVING_BLOCK]
            grasp_position = hand_position + _rotate(_HAND_TO_GRASP_POSITION, hand_orientation)
            # The robot base and tracked ground are fixed for this task; their planning
            # transforms were initialized once above. The target changes only with the phase.
            orientation_dot = abs(float(np.dot(hand_orientation, _GRASP_ORIENTATION)))
            phase_changed = fsm.tick(
                GuardInput(
                    position_error=float(np.linalg.norm(hand_position - hand_target)),
                    orientation_error=2.0 * float(np.arccos(np.clip(orientation_dot, 0.0, 1.0))),
                    finger_positions=tuple(float(value) for value in joint_positions[finger_indices]),
                    object_height=float(moving_position[2]),
                    grasp_distance=float(np.linalg.norm(grasp_position - moving_position)),
                    placement_error=float(np.linalg.norm(moving_position - place_position)),
                    object_linear_speed=float(np.linalg.norm(block_linear_velocities.numpy()[_MOVING_BLOCK])),
                    object_angular_speed=float(np.linalg.norm(block_angular_velocities.numpy()[_MOVING_BLOCK])),
                ),
                simulation_time,
            )

            if phase_changed:
                hand_target = np.asarray(fsm.target_position) - _rotate(_HAND_TO_GRASP_POSITION, _GRASP_ORIENTATION)
            if controller_phase is None or phase_changed:
                target = robot_spec.spatial_state(
                    names=[_TOOL_FRAME],
                    positions=wp.array([hand_target], dtype=wp.float32, device="cpu"),
                    orientations=wp.array([_GRASP_ORIENTATION], dtype=wp.float32, device="cpu"),
                    as_robot_state=True,
                )
                estimated = robot_spec.joint_state(
                    positions=wp.array(joint_positions, dtype=wp.float32, device="cpu"), as_robot_state=True
                )
                if not controller.reset(estimated_state=estimated, t=simulation_time):
                    raise RuntimeError(f"cuMotion RMPflow reset failed in {fsm.phase}.")
                controller_phase = fsm.phase
            # RMPflow integrates from its last reset; measured joints remain the FSM guard input.
            arm_state = controller.forward(setpoint_state=target, t=simulation_time)
            desired = mg.combine_robot_states(arm_state, finger_states[fsm.close_fingers])
            if desired is None or desired.joints is None or desired.joints.positions is None:
                raise RuntimeError("Could not combine RMPflow and finger RobotState commands.")
            joints = desired.joints
            articulation.set_dof_position_targets(joints.positions, dof_indices=joints.position_indices)
            if joints.velocities is not None:
                articulation.set_dof_velocity_targets(joints.velocities, dof_indices=joints.velocity_indices)
            # The arm drives' gains alone let gravity hold the hand centimeters from its target, so the arm
            # also applies the efforts that cancel gravity in the measured configuration.
            gravity_efforts = articulation.get_dof_gravity_compensation_forces(dof_indices=arm_indices)
            articulation.set_dof_efforts(gravity_efforts, dof_indices=arm_indices)
            yield
            simulation_time += _PHYSICS_DT
            # <end-pick-place-step-snippet>

        print(f"Transfer {transfer_index + 1} completed: {description}.")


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
        planning_context = make_usd_context(Backend.OPENUSD)
        planning_context.create_from_string(_author_stage(context))
        cleanup.callback(planning_context.close)
        context.finalize()

        renderer = make_renderer(render_config)
        cleanup.callback(renderer.close)
        simulation = make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        cleanup.enter_context(simulation)
        simulation.create()
        control = PythonParticipant(lambda _: _run(context, planning_context), rate=RATE)

        viewport = Viewport(
            RenderProductSource(context, _PRODUCT_PATH),
            navigation=CameraNavigation(path=_CAMERA_PATH, eye=(2.15, -1.75, 1.3), target=(0.3, 0.15, 0.45)),
        )
        cleanup.enter_context(viewport)
        viewer = Viewer(
            viewport,
            ViewerConfig(
                title="Pick-and-Place State Machine",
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
