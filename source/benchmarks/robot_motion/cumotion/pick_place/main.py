# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark cumotion pick_place control and physics throughput."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.client.prims.physics import Articulation, RigidBody
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.robot_motion.cumotion import CumotionWorldInterface, RmpFlowController, load_cumotion_supported_robot
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path
from state_machine import GuardInput, PickPlaceStateMachine

_ROBOT_PATH = "/World/Franka"
_GROUND_COLLISION_PATH = "/World/Ground/Plane"
_BLOCK_PATHS = ("/World/Block0", "/World/Block1")
_SUPPORT_BLOCK, _MOVING_BLOCK = (0, 1)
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
_GRASP_ORIENTATION = np.asarray((0.0, 1.0, 0.0, 0.0))
_HAND_TO_GRASP_POSITION = np.asarray((0.0, 0.0, 0.1034))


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
    return (positions[0, index].astype(np.float64, copy=True), orientation)


def _author_stage(context: LocalContext, physics_device: str) -> str:
    """Author the scene and return the USDA text of the environment, without the robot.

    Args:
        context: Scene context to populate.
        physics_device: Physics execution device.

    Returns:
        USDA text of the environment without the robot.
    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.meshes import Mesh
    from isaacsim.client.prims.physics import ColliderBody, RigidBody
    from isaacsim.client.prims.physics_scenes import PhysxScene
    from isaacsim.client.prims.shapes import Cube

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
    scene.set_gravities([0.0, 0.0, -9.81])
    scene.set_enabled_gpu_dynamics(np.array([physics_device == "gpu"]))
    scene.set_broadphase_types("GPU" if physics_device == "gpu" else "MBP")
    environment_text = context.export_to_string()
    # OVStage resolves the remote asset once finalize() moves the stage there.
    stage.add_reference(_FRANKA_USD, _ROBOT_PATH)
    return environment_text


def _full_command(values: wp.array, indices: wp.array, dof_count: int) -> np.ndarray:
    """Expand a sparse joint command into articulation order.

    Args:
        values: Joint command or position values.
        indices: Controlled joint indices.
        dof_count: Total articulation degrees of freedom.

    Returns:
        Joint command expanded into articulation order.
    """
    command = np.zeros((1, dof_count), dtype=np.float32)
    command[0, indices.numpy()] = values.numpy()
    return command


def _simulation_steps(
    articulation: Articulation,
    blocks: RigidBody,
    fsm: PickPlaceStateMachine,
    controller: RmpFlowController,
    world_interface: CumotionWorldInterface,
    world_binding: mg.WorldBinding,
    robot_spec: mg.RobotSpec,
    finger_states: dict[bool, mg.RobotState],
    time_step: float,
) -> Iterator[tuple[PickPlaceStateMachine, np.ndarray, np.ndarray]]:
    """Command one physics step and yield the current state machine with the state it measured.

    Args:
        articulation: Controlled robot articulation.
        blocks: Simulated rigid blocks.
        fsm: State machine tracking the current transfer phase.
        controller: Configured motion controller.
        world_interface: Collision-world interface used by the controller.
        world_binding: Collision-world binding for the motion controller.
        robot_spec: Shared joint and site interface.
        finger_states: Open and closed finger target states.
        time_step: Simulated seconds per physics step.

    Yields:
        Current transfer state, measured joint positions, and hand position, once the next physics step is
        commanded.

    Raises:
        RuntimeError: The RMPflow controller cannot be reset or its commands cannot be combined with the finger
            commands.
    """
    dof_names = list(articulation.dof_names)
    link_names = list(articulation.link_names)
    finger_indices = [dof_names.index(name) for name in _FINGER_JOINTS]
    arm_indices = [index for index in range(len(dof_names)) if index not in finger_indices]
    hand_link_index = link_names.index(_TOOL_FRAME)
    root_link_index = link_names.index(_ROOT_LINK)
    simulation_time = 0.0
    for transfer_index in range(len(_TRANSFERS)):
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
        while not fsm.is_done or transfer_index == len(_TRANSFERS) - 1:
            joint_positions = articulation.get_dof_positions().numpy()[0].copy()
            link_positions, link_orientations = articulation.get_link_world_poses()
            link_positions, link_orientations = link_positions.numpy(), link_orientations.numpy()
            hand_position, hand_orientation = _link_pose(link_positions, link_orientations, hand_link_index)
            root_position, root_orientation = _link_pose(link_positions, link_orientations, root_link_index)
            block_positions = blocks.get_world_poses()[0].numpy().astype(np.float64, copy=True)
            block_linear_velocities, block_angular_velocities = blocks.get_velocities()
            moving_position = block_positions[_MOVING_BLOCK]
            grasp_position = hand_position + _rotate(_HAND_TO_GRASP_POSITION, hand_orientation)
            world_interface.update_world_to_robot_root_transforms(
                (
                    wp.array([root_position], dtype=wp.float32, device="cpu"),
                    wp.array([root_orientation], dtype=wp.float32, device="cpu"),
                )
            )
            world_binding.synchronize_transforms()
            hand_target = np.asarray(fsm.target_position) - _rotate(_HAND_TO_GRASP_POSITION, _GRASP_ORIENTATION)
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
            arm_state = controller.forward(setpoint_state=target, t=simulation_time)
            desired = mg.combine_robot_states(arm_state, finger_states[fsm.close_fingers])
            if desired is None or desired.joints is None:
                raise RuntimeError("Could not combine RMPflow and finger RobotState commands.")
            joints = desired.joints
            for values, indices, setter in (
                (joints.positions, joints.position_indices, articulation.set_dof_position_targets),
                (joints.velocities, joints.velocity_indices, articulation.set_dof_velocity_targets),
                (joints.efforts, joints.effort_indices, articulation.set_dof_efforts),
            ):
                if values is not None:
                    setter(_full_command(values, indices, len(dof_names)))
            # The arm drives' gains alone let gravity hold the hand centimeters from its target, so the arm also
            # applies the efforts that cancel gravity in the measured configuration.
            gravity_efforts = articulation.get_dof_gravity_compensation_forces(dof_indices=arm_indices)
            articulation.set_dof_efforts(gravity_efforts, dof_indices=arm_indices)
            yield fsm, joint_positions, hand_position
            simulation_time += time_step


class Workload:
    """One controller update, completed physics step, and state read for validation.

    Args:
        time_step: Simulated seconds per physics step.
        physics_device: CPU or GPU dynamics backend.
    """

    def __init__(self, time_step: float = 0.005, physics_device: str = "cpu") -> None:
        self.time_step = time_step
        self.physics_device = physics_device
        self.rate = RationalRate.from_hz(1.0 / time_step)
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.completed_steps = 0
        self.control_steps = 0
        self.phase_progressed = False

    def setup(self) -> None:
        """Create the scene, attach physics and control, and settle the reset state outside timing."""
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        environment_text = _author_stage(context, self.physics_device)
        # Keep planning obstacles on OpenUSD while the finalized simulation runs on OVStage.
        planning_context = self.resources.enter_context(closing(make_usd_context(Backend.OPENUSD)))
        planning_context.create_from_string(environment_text)
        # Move the authored stage to OVStage, which the physics participant simulates.
        context.finalize()
        physics_config = PhysicsConfig()
        physics_config.rate = self.rate
        # Nothing renders, so physics does not publish poses to the stage; the client reads take engine state.
        physics_config.publish_transforms = False
        # The settling activation loads cuMotion and builds RMPflow, which takes longer than the default
        # activation limit on a cold machine.
        self.simulation = self.resources.enter_context(
            make_simulation(context.stage_id, activation_timeout_ns=420_000_000_000)
        )
        self.simulation.create()
        # Physics runs first at each time, so control reads the state of the step that just completed.
        self.simulation.attach_participant("physics", make_physics(physics_config), position=2)
        self.simulation.attach_participant(
            "control",
            PythonParticipant(lambda _: self._control(context, planning_context), rate=self.rate),
            position=3,
        )
        # Time zero attaches the engine and resets the robot and blocks; one step settles them before control starts.
        self.simulation.step(1)
        self.simulation.step(self.period.time_at(1) - self.period.time_at(0))
        self.initial_time = self.simulation.current_time

    def _control(self, context: LocalContext, planning_context: UsdContext) -> Iterator[None]:
        """Settle the reset state, then run the pick-and-place controller before every physics step.

        Args:
            context: Finalized scene context used by the physics clients.
            planning_context: OpenUSD context holding the planning obstacles.

        Yields:
            Control to the next physics step.

        Raises:
            RuntimeError: If the Franka articulation does not match the expected joint and link names.
        """
        robot = Articulation(context, _ROBOT_PATH)
        blocks = RigidBody(context, list(_BLOCK_PATHS))
        dof_names = list(robot.dof_names)
        link_names = list(robot.link_names)
        try:
            hand_link_index = link_names.index(_TOOL_FRAME)
            root_link_index = link_names.index(_ROOT_LINK)
            home = np.asarray([_HOME_POSITIONS[name] for name in dof_names], dtype=np.float32)
        except (KeyError, ValueError) as error:
            raise RuntimeError("The Franka articulation does not match the expected joint/link names.") from error
        robot.set_dof_positions(home.reshape(1, -1))
        robot.set_dof_position_targets(home.reshape(1, -1))
        robot.set_dof_velocities(np.zeros((1, len(dof_names)), dtype=np.float32))
        blocks.set_world_poses(
            positions=_INITIAL_BLOCK_POSITIONS.copy(),
            orientations=np.tile(np.asarray((0.0, 0.0, 0.0, 1.0), dtype=np.float32), (len(_BLOCK_PATHS), 1)),
        )
        blocks.set_velocities(
            linear_velocities=np.zeros((len(_BLOCK_PATHS), 3), dtype=np.float32),
            angular_velocities=np.zeros((len(_BLOCK_PATHS), 3), dtype=np.float32),
        )
        yield
        link_positions, link_orientations = robot.get_link_world_poses()
        link_positions, link_orientations = link_positions.numpy(), link_orientations.numpy()
        initial_hand_position, _ = _link_pose(link_positions, link_orientations, hand_link_index)
        root_position, root_orientation = _link_pose(link_positions, link_orientations, root_link_index)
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
        cumotion_robot = load_cumotion_supported_robot("franka")
        site_space = list(cumotion_robot.robot_description.tool_frame_names())
        robot_spec = mg.RobotSpec(joint_space=dof_names, site_space=site_space)
        block_positions = blocks.get_world_poses()[0].numpy().astype(np.float64, copy=True)
        place_position = block_positions[_SUPPORT_BLOCK].copy()
        place_position[2] += _BLOCK_SIZE
        fsm = PickPlaceStateMachine()
        fsm.reset(
            transfer_index=0,
            pick_position=block_positions[_MOVING_BLOCK],
            place_position=place_position,
            time=0.0,
        )
        self.initial_hand_target = np.asarray(fsm.target_position) - _rotate(
            _HAND_TO_GRASP_POSITION, _GRASP_ORIENTATION
        )
        self.initial_approach_error = float(np.linalg.norm(initial_hand_position - self.initial_hand_target))
        controller = RmpFlowController(
            cumotion_robot=cumotion_robot,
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
        for fsm, self.positions, self.hand_position in _simulation_steps(
            robot,
            blocks,
            fsm,
            controller,
            world_interface,
            world_binding,
            robot_spec,
            finger_states,
            self.time_step,
        ):
            self.phase_progressed |= fsm.phase != "approach_pick"
            yield
            self.control_steps += 1

    def run(self) -> None:
        """Complete one measured simulation frame."""
        # Frame zero follows the settling step.
        frame = self.completed_steps + 1
        self.simulation.step(self.period.time_at(frame + 1) - self.period.time_at(frame))
        self.completed_steps += 1

    def validate(self) -> bool:
        """Check that simulation advanced with finite state.

        Returns:
            Whether the measured workload meets its acceptance criteria.
        """
        if self.completed_steps == 0:
            return False
        final_approach_error = float(np.linalg.norm(self.hand_position - self.initial_hand_target))
        elapsed = self.period.time_at(self.completed_steps + 1) - self.period.time_at(1)
        return bool(
            self.control_steps == self.completed_steps
            and self.simulation.current_time - self.initial_time == elapsed
            and np.isfinite(self.positions).all()
            and np.isfinite(final_approach_error)
            and (self.phase_progressed or final_approach_error < self.initial_approach_error)
        )

    def teardown(self) -> None:
        """Release the simulation with its participants, then both stages."""
        self.resources.close()


def main() -> None:
    """Run the workload and reject invalid results.

    Raises:
        RuntimeError: The benchmark result reports an invalid status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output")
    parser.add_argument("--physics-device", choices=("cpu", "gpu"), default="cpu")
    parser.add_argument("--time-step", type=float, default=0.005)
    parser.add_argument("--warmup-frames", type=int, default=100)
    parser.add_argument("--measured-frames", type=int, default=1000)
    args = parser.parse_args()
    workload = benchmark.workflow(
        "benchmarks.robot_motion.cumotion.pick_place",
        metrics=("simulation",),
        resources=("cpu", "gpu"),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="fetched",
    )(Workload)
    result = benchmark.run(
        workload,
        parameters={
            "time_step": args.time_step,
            "physics_device": args.physics_device,
        },
        output=args.output,
    )
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
