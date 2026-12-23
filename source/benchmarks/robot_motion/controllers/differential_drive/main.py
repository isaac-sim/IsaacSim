# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark controllers differential_drive control and physics throughput."""

from __future__ import annotations

import argparse
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx  # noqa: F401
import isaacsim.robot_motion.motion_generation as mg
import numpy as np
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.robot_motion import controllers
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path

ROBOT_PATH = "/turtlebot3"
ARTICULATION_PATH = f"{ROBOT_PATH}/Geometry/base_footprint/base_link"
LEFT_WHEEL_JOINT = "wheel_left_joint"
RIGHT_WHEEL_JOINT = "wheel_right_joint"
WHEEL_RADIUS = 0.033
WHEEL_BASE = 0.16
LINEAR_SPEED = 0.15
YAW_RATE = 1.0
MAX_YAW_RATE = 1.0
_ASSET_ROOT = get_asset_root_path()
TURTLEBOT_USD = posixpath.join(
    _ASSET_ROOT, "Isaac/Robots_Multiphysics/Turtlebot/Turtlebot3/turtlebot3_burger/turtlebot3_burger.usda"
)


def _author_stage(context: LocalContext, physics_device: str) -> None:
    """Author the TurtleBot3 Burger environment.

    Args:
        context: Scene context to populate.
        physics_device: Physics execution device.
    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.physics_scenes import PhysxScene

    stage = Stage(context)
    stage.define_prim("/World")
    GroundPlane.define(context, "/World/Ground", sizes=4.0, colors=[[0.22, 0.24, 0.28]])
    scene = PhysxScene.define(context, "/World/PhysicsScene")
    scene.set_gravities([0.0, 0.0, -9.81])
    scene.set_enabled_gpu_dynamics(np.array([physics_device == "gpu"]))
    scene.set_broadphase_types("GPU" if physics_device == "gpu" else "MBP")
    stage.add_reference(TURTLEBOT_USD, ROBOT_PATH, variants={"Physics": "physics"})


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
        """Create the scene, attach physics and control, and complete time zero."""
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
        # Time zero attaches the engine without integrating.
        self.simulation.step(1)
        self.initial_time = self.simulation.current_time

    def _control(self, context: LocalContext) -> Iterator[None]:
        """Command the wheels before every physics step and read the robot state after it.

        Args:
            context: Finalized scene context used by the physics clients.

        Yields:
            Control to the next physics step.
        """
        robot = Articulation(context, ARTICULATION_PATH)
        robot_spec = mg.RobotSpec(joint_space=list(robot.dof_names), site_space=["control_point"])
        controller = controllers.DifferentialDriveController(
            robot_spec=robot_spec,
            left_wheel_joint=LEFT_WHEEL_JOINT,
            right_wheel_joint=RIGHT_WHEEL_JOINT,
            wheel_radius=WHEEL_RADIUS,
            wheel_base=WHEEL_BASE,
            max_linear_speed=LINEAR_SPEED,
            max_angular_speed=MAX_YAW_RATE,
            device="cpu",
        )
        controller.reset(t=0.0)
        setpoint = robot_spec.spatial_state(
            linear_velocities=wp.array([[LINEAR_SPEED, 0.0, 0.0]], dtype=wp.float32, device="cpu"),
            angular_velocities=wp.array([[0.0, 0.0, YAW_RATE]], dtype=wp.float32, device="cpu"),
            as_robot_state=True,
        )
        self.initial_positions = robot.get_dof_positions().numpy().copy()
        self.initial_xy = robot.get_world_poses()[0].numpy()[0, :2].copy()
        while True:
            desired = controller.forward(setpoint_state=setpoint, t=self.control_steps * self.time_step)
            velocities = wp.array(desired.joints.velocities.numpy().reshape(1, -1), dtype=wp.float32, device="cpu")
            robot.set_dof_velocity_targets(velocities, dof_indices=desired.joints.velocity_indices)
            yield
            self.state = (robot.get_dof_positions().numpy(), robot.get_world_poses()[0].numpy()[0, :2])
            self.control_steps += 1

    def run(self) -> None:
        """Complete one measured simulation frame."""
        self.simulation.step(self.period.time_at(self.completed_steps + 1) - self.period.time_at(self.completed_steps))
        self.completed_steps += 1

    def validate(self) -> bool:
        """Check that simulation advanced with finite state.

        Returns:
            Whether the measured workload meets its acceptance criteria.
        """
        if self.completed_steps == 0:
            return False
        positions, final_xy = self.state
        return bool(
            self.control_steps == self.completed_steps
            and self.simulation.current_time - self.initial_time == self.period.time_at(self.completed_steps)
            and np.isfinite(positions).all()
            and (not np.array_equal(positions, self.initial_positions))
            and np.isfinite(final_xy).all()
            and np.linalg.norm(final_xy - self.initial_xy) > np.finfo(np.float32).eps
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
        "benchmarks.robot_motion.controllers.differential_drive",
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
