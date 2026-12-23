# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark cumotion follow_target control and physics throughput."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.client.prims import Xform
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import Articulation, ColliderBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.robot_motion.cumotion import CumotionWorldInterface, RmpFlowController, load_cumotion_supported_robot
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path

BENCHMARK_ID = "benchmarks.robot_motion.cumotion.follow_target"
ROBOT_PATH = "/World/Franka"
TARGET_PATH = "/World/Target"
TOOL_FRAME = "panda_leftfingertip"
TARGET_POSITION = np.asarray([0.45, 0.0, 0.5], dtype=np.float32)
# Obstacle scene: a downward-facing target beside a static obstacle cube.
OBSTACLE_TARGET_POSITION = np.asarray([0.5, 0.0, 0.7], dtype=np.float32)
# Tool facing down: a half turn about y, in xyzw order.
OBSTACLE_TARGET_ORIENTATION = np.asarray([0.0, 1.0, 0.0, 0.0], dtype=np.float32)
OBSTACLE_PATH = "/World/Obstacle"
OBSTACLE_POSITION = [0.4, 0.0, 0.65]
OBSTACLE_SIZE = 0.05
DEFAULT_JOINT_POSITIONS = {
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
_ASSET_ROOT = get_asset_root_path()
FRANKA_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda")


def _author_stage(context: LocalContext, physics_device: str, obstacle: bool) -> None:
    """Author the standalone Franka stage.

    Args:
        context: Scene context to populate.
        physics_device: Physics execution device.
        obstacle: Author the obstacle-scene target pose and a static obstacle cube.
    """
    stage = Stage(context)
    stage.define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=2.2, colors=[[0.22, 0.24, 0.28]]).set_local_poses(
        translations=[0.3, 0.0, 0.0]
    )
    target = Cube.define(context, TARGET_PATH, sizes=0.04, colors=[[0.85, 0.12, 0.08]])
    if obstacle:
        target.set_local_poses(
            translations=OBSTACLE_TARGET_POSITION.tolist(),
            orientations=OBSTACLE_TARGET_ORIENTATION.tolist(),
        )
        Cube.define(context, OBSTACLE_PATH, sizes=OBSTACLE_SIZE).set_local_poses(translations=OBSTACLE_POSITION)
        ColliderBody.apply(context, OBSTACLE_PATH)
    else:
        target.set_local_poses(translations=TARGET_POSITION.tolist())
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_gravities([0.0, 0.0, -9.81])
    scene.set_enabled_gpu_dynamics(np.array([physics_device == "gpu"]))
    scene.set_broadphase_types("GPU" if physics_device == "gpu" else "MBP")
    stage.add_reference(FRANKA_USD, ROBOT_PATH)


def _set_natural_robot_pose(robot: Articulation) -> None:
    """Move Franka to a relaxed initial configuration before starting RMPflow.

    Args:
        robot: Controlled robot articulation.
    """
    positions = np.asarray([[DEFAULT_JOINT_POSITIONS.get(name, 0.0) for name in robot.dof_names]], dtype=np.float32)
    robot.set_dof_positions(positions)
    robot.set_dof_position_targets(positions)


class Workload:
    """One controller update, completed physics step, and state read for validation.

    Args:
        time_step: Simulated seconds per physics step.
        physics_device: CPU or GPU dynamics backend.
        obstacle: Use the obstacle-scene target pose and avoid a static obstacle cube.
    """

    def __init__(self, time_step: float = 0.005, physics_device: str = "cpu", obstacle: bool = False) -> None:
        self.time_step = time_step
        self.physics_device = physics_device
        self.obstacle = obstacle
        self.target_position = OBSTACLE_TARGET_POSITION if obstacle else TARGET_POSITION
        self.rate = RationalRate.from_hz(1.0 / time_step)
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.completed_steps = 0
        self.control_steps = 0

    def setup(self) -> None:
        """Create the scene, attach physics and control, and settle the natural pose outside timing."""
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        _author_stage(context, self.physics_device, self.obstacle)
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
            "control", PythonParticipant(lambda _: self._control(context), rate=self.rate), position=3
        )
        # Time zero attaches the engine and sets the natural pose; one step settles it before RMPflow starts.
        self.simulation.step(1)
        self.simulation.step(self.period.time_at(1) - self.period.time_at(0))
        self.initial_time = self.simulation.current_time

    def _control(self, context: LocalContext) -> Iterator[None]:
        """Settle the natural pose, then run RMPflow before every physics step and read the result after it.

        Args:
            context: Finalized scene context used by the physics clients.

        Yields:
            Control to the next physics step.

        Raises:
            RuntimeError: If the cuMotion configuration lacks the tool frame or RMPflow cannot reset.
        """
        robot = Articulation(context, ROBOT_PATH)
        _set_natural_robot_pose(robot)
        yield
        robot_joint_space = list(robot.dof_names)
        robot_config = load_cumotion_supported_robot("franka")
        robot_site_space = list(robot_config.robot_description.tool_frame_names())
        robot_spec = mg.RobotSpec(joint_space=robot_joint_space, site_space=robot_site_space)
        if TOOL_FRAME not in robot_site_space:
            raise RuntimeError(f"Franka cuMotion configuration does not expose tool frame {TOOL_FRAME!r}.")
        world_interface = CumotionWorldInterface(device="cpu")
        world_interface.update_world_to_robot_root_transforms(poses=robot.get_world_poses())
        if self.obstacle:
            obstacle = Xform(context, OBSTACLE_PATH)
            world_interface.add_cubes(
                prim_paths=[OBSTACLE_PATH],
                sizes=wp.array([OBSTACLE_SIZE], dtype=wp.float32, device="cpu"),
                scales=wp.array([[1.0, 1.0, 1.0]], dtype=wp.float32, device="cpu"),
                safety_tolerances=wp.array([0.0], dtype=wp.float32, device="cpu"),
                poses=obstacle.get_world_poses(),
                enabled_array=wp.array([True], dtype=wp.bool, device="cpu"),
            )
        controller = RmpFlowController(
            cumotion_robot=robot_config,
            cumotion_world_interface=world_interface,
            robot_spec=robot_spec,
            tool_frame=TOOL_FRAME,
        )
        setpoint = robot_spec.spatial_state(
            names=[TOOL_FRAME],
            positions=wp.array([self.target_position], dtype=wp.float32, device="cpu"),
            orientations=(
                wp.array([OBSTACLE_TARGET_ORIENTATION], dtype=wp.float32, device="cpu") if self.obstacle else None
            ),
            as_robot_state=True,
        )
        if not controller.reset(
            estimated_state=robot_spec.joint_state(
                positions=robot.get_dof_positions(), velocities=robot.get_dof_velocities(), as_robot_state=True
            ),
            t=0.0,
        ):
            raise RuntimeError("RmpFlowController failed to reset from the measured Franka state.")
        self.initial_positions = robot.get_dof_positions().numpy().copy()
        self.robot_config = robot_config
        self.controlled_indices = robot.get_dof_indices(robot_config.controlled_joint_names).numpy()
        initial_tool_position = np.asarray(
            robot_config.kinematics.pose(self.initial_positions[0, self.controlled_indices], TOOL_FRAME).translation
        )
        self.initial_target_error = float(np.linalg.norm(initial_tool_position - self.target_position))
        while True:
            # The settling step precedes every controlled step.
            if self.obstacle:
                world_interface.update_obstacle_transforms([OBSTACLE_PATH], obstacle.get_world_poses())
            desired = controller.forward(
                setpoint_state=setpoint,
                t=(self.control_steps + 1) * self.time_step,
            )
            joints = desired.joints
            positions = robot.get_dof_positions().numpy().copy()
            positions[:, joints.position_indices.numpy()] = joints.positions.numpy()
            robot.set_dof_position_targets(positions)
            yield
            self.positions = robot.get_dof_positions().numpy()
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
        positions = self.positions
        final_tool_position = np.asarray(
            self.robot_config.kinematics.pose(positions[0, self.controlled_indices], TOOL_FRAME).translation
        )
        final_target_error = float(np.linalg.norm(final_tool_position - self.target_position))
        elapsed = self.period.time_at(self.completed_steps + 1) - self.period.time_at(1)
        return bool(
            self.control_steps == self.completed_steps
            and self.simulation.current_time - self.initial_time == elapsed
            and np.isfinite(positions).all()
            and (not np.array_equal(positions, self.initial_positions))
            and np.isfinite(final_target_error)
            and final_target_error < self.initial_target_error
        )

    def teardown(self) -> None:
        """Release the simulation with its participants, then the stage."""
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
    parser.add_argument("--measured-frames", "--num-frames", type=int, default=1000)
    parser.add_argument("--benchmark-id", default=BENCHMARK_ID, help="Result identity for CI benchmark variants")
    parser.add_argument("--obstacle", action="store_true", help="Move the target beside a static obstacle cube")
    args = parser.parse_args()
    workload = benchmark.workflow(
        args.benchmark_id,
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
            "obstacle": args.obstacle,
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
