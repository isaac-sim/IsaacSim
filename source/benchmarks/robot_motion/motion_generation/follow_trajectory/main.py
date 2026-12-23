# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark motion_generation follow_trajectory control and physics throughput."""

from __future__ import annotations

import argparse
import math
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack, closing
from itertools import count

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path

_TRAJECTORY_COMPLETED = mg.SignalKey("trajectory_completed", wp.bool)
_ROBOT_PATH = "/World/Franka"
_ASSET_ROOT = get_asset_root_path()
_FRANKA_USD = posixpath.join(_ASSET_ROOT, "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda")
_ARM_JOINTS = tuple(f"panda_joint{index}" for index in range(1, 8))
_FINGER_JOINTS = ("panda_finger_joint1", "panda_finger_joint2")
_POSE_A = (0.012, -0.568, 0.0, -2.811, 0.0, 3.037, 0.741)
_POSE_B = (0.33, 0.114, 0.314, -2.291, -0.168, 3.022, 0.741)
_FINGER_POSITION = 0.04


def _author_stage(context: LocalContext, physics_device: str) -> None:
    """Author the Franka scene.

    Args:
        context: Scene context to populate.
        physics_device: Physics execution device.
    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.physics_scenes import PhysxScene

    stage = Stage(context)
    stage.define_prim("/World")
    ground = GroundPlane.define(context, "/World/Ground", sizes=2.2, colors=[[0.22, 0.24, 0.28]])
    ground.set_local_poses(translations=[0.25, 0.15, 0.0])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_gravities([0.0, 0.0, -9.81])
    scene.set_enabled_gpu_dynamics(np.array([physics_device == "gpu"]))
    scene.set_broadphase_types("GPU" if physics_device == "gpu" else "MBP")
    stage.add_reference(_FRANKA_USD, _ROBOT_PATH)


def _make_joint_pose(dof_names: list[str], arm_positions: tuple[float, ...]) -> np.ndarray:
    """Build one named Franka pose in articulation order.

    Args:
        dof_names: Articulation degree-of-freedom names in state order.
        arm_positions: Positions for the seven Franka arm joints.

    Returns:
        Joint positions in articulation order.

    Raises:
        RuntimeError: The Franka articulation is missing expected joints.
    """
    expected_names = (*_ARM_JOINTS, *_FINGER_JOINTS)
    missing = [name for name in expected_names if name not in dof_names]
    if missing:
        raise RuntimeError(f"Franka articulation is missing joints: {', '.join(missing)}")
    positions_by_name = dict(zip(_ARM_JOINTS, arm_positions, strict=True))
    positions_by_name.update(dict.fromkeys(_FINGER_JOINTS, _FINGER_POSITION))
    return np.asarray([positions_by_name[name] for name in dof_names], dtype=np.float32)


def _make_trajectory(pose_a: np.ndarray, pose_b: np.ndarray, dof_names: list[str]) -> mg.Trajectory:
    """Time-parameterize a two-pose Franka round trip.

    Args:
        pose_a: Starting joint positions in articulation order.
        pose_b: Opposite joint positions in articulation order.
        dof_names: Articulation degree-of-freedom names in state order.

    Returns:
        Time-parameterized joint trajectory from pose A to pose B and back.
    """
    maximum_velocities = np.asarray([0.55 if name in _ARM_JOINTS else 0.08 for name in dof_names], dtype=np.float32)
    maximum_accelerations = np.asarray([1.2 if name in _ARM_JOINTS else 0.2 for name in dof_names], dtype=np.float32)
    waypoints = np.asarray([pose_a, pose_b, pose_a], dtype=np.float32)
    path = mg.Path(wp.array(waypoints, dtype=wp.float32, device="cpu"))
    return path.to_minimal_time_joint_trajectory(
        max_velocities=maximum_velocities,
        max_accelerations=maximum_accelerations,
        robot_spec=mg.RobotSpec(joint_space=dof_names, signals=[_TRAJECTORY_COMPLETED]),
        active_joints=dof_names,
    )


def _full_command(values: wp.array, indices: wp.array, dof_count: int) -> np.ndarray:
    """Expand a named joint command into articulation order.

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

    def setup(self) -> None:
        """Create the scene, attach physics and control, and settle pose A outside timing."""
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        _author_stage(context, self.physics_device)
        # Move the authored stage to OVStage, which the physics participant simulates.
        context.finalize()
        physics_config = PhysicsConfig()
        physics_config.rate = self.rate
        # Nothing renders, so physics does not publish poses to the stage; the client reads take engine state.
        physics_config.publish_transforms = False
        self.simulation = self.resources.enter_context(make_simulation(context.stage_id))
        self.simulation.create()
        # Physics runs first at each time, so control reads the state of the step that just completed.
        self.simulation.attach_participant("physics", make_physics(physics_config), position=2)
        self.simulation.attach_participant(
            "control", PythonParticipant(lambda _: self._control(context), rate=self.rate), position=3
        )
        # Time zero attaches the engine and sets pose A; one step settles it before the trajectory starts.
        self.simulation.step(1)
        self.simulation.step(self.period.time_at(1) - self.period.time_at(0))
        self.initial_time = self.simulation.current_time

    def _control(self, context: LocalContext) -> Iterator[None]:
        """Settle pose A, then command the round trip before every physics step, repeating it.

        Args:
            context: Finalized scene context used by the physics clients.

        Yields:
            Control to the next physics step.

        Raises:
            RuntimeError: If the Franka articulation is missing or the follower rejects its trajectory.
        """
        robot = Articulation(context, _ROBOT_PATH)
        if len(robot.paths) != 1:
            raise RuntimeError(f"The Franka articulation was not found at {_ROBOT_PATH}.")
        dof_names = list(robot.dof_names)
        pose_a = _make_joint_pose(dof_names, _POSE_A)
        pose_b = _make_joint_pose(dof_names, _POSE_B)
        trajectory = _make_trajectory(pose_a, pose_b, dof_names)
        robot.set_dof_positions(pose_a.reshape(1, -1))
        robot.set_dof_position_targets(pose_a.reshape(1, -1))
        yield
        follower = mg.TrajectoryFollower(trajectory.robot_spec, completion_signal=_TRAJECTORY_COMPLETED)
        self.initial_positions = robot.get_dof_positions().numpy().copy()
        endpoint_step = math.ceil(trajectory.duration / self.time_step)
        while True:
            follower.set_trajectory(trajectory)
            if not follower.reset(t=0.0):
                raise RuntimeError("TrajectoryFollower rejected the Franka trajectory.")
            for trajectory_step in count():
                simulation_time = (
                    trajectory.duration if trajectory_step == endpoint_step else trajectory_step * self.time_step
                )
                desired = follower.forward(t=simulation_time)
                if desired is None:
                    raise RuntimeError("TrajectoryFollower failed to sample the Franka trajectory.")
                if desired.signals[_TRAJECTORY_COMPLETED].numpy()[0]:
                    break
                if desired.joints is None or desired.joints.positions is None:
                    raise RuntimeError("TrajectoryFollower returned no Franka joint command.")
                joints = desired.joints
                for values, indices, setter in (
                    (joints.positions, joints.position_indices, robot.set_dof_position_targets),
                    (joints.velocities, joints.velocity_indices, robot.set_dof_velocity_targets),
                    (joints.efforts, joints.effort_indices, robot.set_dof_efforts),
                ):
                    if values is not None:
                        setter(_full_command(values, indices, len(dof_names)))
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
        elapsed = self.period.time_at(self.completed_steps + 1) - self.period.time_at(1)
        return bool(
            self.control_steps == self.completed_steps
            and self.simulation.current_time - self.initial_time == elapsed
            and np.isfinite(self.positions).all()
            and (not np.array_equal(self.positions, self.initial_positions))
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
    parser.add_argument("--measured-frames", type=int, default=1000)
    args = parser.parse_args()
    workload = benchmark.workflow(
        "benchmarks.robot_motion.motion_generation.follow_trajectory",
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
