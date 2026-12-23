# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark Nova Carter robots turning in a warehouse with standalone OvPhysX."""

from __future__ import annotations

import argparse
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.client.prims import Xform
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path

BENCHMARK_ID = "benchmarks.physics.robots.nova_carter"
ROBOT_ASSET = "Isaac/Robots_Multiphysics/NVIDIA/NovaCarter/nova_carter.usda"
WAREHOUSE_ASSET = "Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
WAREHOUSE_FRICTION_OFFSET_THRESHOLD = 0.0004
WAREHOUSE_FRICTION_CORRELATION_DISTANCE = 0.00025
MAX_IN_LINE = 10
# The asset applies the articulation root API to this child of the referenced prim.
ARTICULATION_ROOT = "chassis_link"
WHEEL_JOINTS = ["joint_wheel_left", "joint_wheel_right"]
WHEEL_VELOCITIES = [0.0, 5.0]
# The uncommanded left wheel may roll slightly while the robot turns about it.
MAX_LEFT_WHEEL_SPEED = 0.5


class Workload:
    """Complete one physics step for robots driving one wheel.

    Args:
        num_robots: Number of robots to simulate.
        time_step: Simulated seconds per physics step.
        physics_device: CPU or GPU dynamics backend.
    """

    def __init__(self, num_robots: int = 1, time_step: float = 0.005, physics_device: str = "cpu") -> None:
        self.num_robots = num_robots
        self.time_step = time_step
        self.physics_device = physics_device
        self.rate = RationalRate.from_hz(1.0 / time_step)
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.frames = 0
        self.control_steps = 0

    def setup(self) -> None:
        """Load the warehouse and robots, attach physics and control, and complete time zero."""
        asset_root = get_asset_root_path()
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        stage = Stage(context)
        stage.define_prim("/World")
        # The reference brings the warehouse's default prim, without its own physics scene.
        stage.add_reference(f"{asset_root}/{WAREHOUSE_ASSET}", "/World/Warehouse")
        scene = PhysxScene.define(context, "/World/PhysicsScene")
        scene.set_gravities([0.0, 0.0, -9.81])
        scene.set_attribute_values("physxScene:frictionOffsetThreshold", WAREHOUSE_FRICTION_OFFSET_THRESHOLD)
        scene.set_attribute_values("physxScene:frictionCorrelationDistance", WAREHOUSE_FRICTION_CORRELATION_DISTANCE)
        scene.set_enabled_gpu_dynamics(self.physics_device == "gpu")
        scene.set_broadphase_types("GPU" if self.physics_device == "gpu" else "MBP")
        robot_paths = [f"/World/Robot_{index}" for index in range(self.num_robots)]
        for path in robot_paths:
            stage.add_reference(f"{asset_root}/{ROBOT_ASSET}", path)
        # Move the authored stage to OVStage, which loads the assets and the physics participant simulates.
        context.finalize()
        grid = [[-2.0 * (index % MAX_IN_LINE), -2.0 * (index // MAX_IN_LINE), 0.0] for index in range(self.num_robots)]
        Xform(context, robot_paths).set_world_poses(positions=grid, orientations=[0.0, 0.0, 0.0, 1.0])
        physics_config = PhysicsConfig()
        physics_config.rate = self.rate
        # Nothing renders, so physics does not publish poses to the stage; the client reads take engine state.
        physics_config.publish_transforms = False
        self.simulation = self.resources.enter_context(make_simulation(context.stage_id))
        self.simulation.create()
        # Physics runs first at each time, so control reads the state of the step that just completed.
        self.simulation.attach_participant("physics", make_physics(physics_config), position=2)
        self.simulation.attach_participant(
            "control", PythonParticipant(lambda _: self._control(context, robot_paths), rate=self.rate), position=3
        )
        # Time zero attaches the engine without integrating.
        self.simulation.step(1)
        self.initial_time = self.simulation.current_time

    def _control(self, context: LocalContext, robot_paths: list[str]) -> Iterator[None]:
        """Command the wheel velocities, then read the robot state after every physics step.

        Args:
            context: Finalized scene context used by the physics clients.
            robot_paths: Robot prims whose child carries the articulation root.

        Yields:
            Control to the next physics step.
        """
        robots = Articulation(context, [f"{path}/{ARTICULATION_ROOT}" for path in robot_paths])
        wheels = robots.get_dof_indices(WHEEL_JOINTS).numpy().tolist()
        robots.switch_dof_control_mode("velocity", dof_indices=wheels)
        targets = np.tile(np.asarray(WHEEL_VELOCITIES, dtype=np.float32), (self.num_robots, 1))
        robots.set_dof_velocity_targets(targets, dof_indices=wheels)
        while True:
            yield
            translations, orientations = robots.get_world_poses()
            self.state = (
                robots.get_dof_positions().numpy(),
                robots.get_dof_velocities().numpy(),
                translations.numpy(),
                orientations.numpy(),
            )
            self.wheel_velocities = self.state[1][:, wheels]
            self.control_steps += 1

    def run(self) -> None:
        """Finish one physics step and read its state on the host."""
        self.simulation.step(self.period.time_at(self.frames + 1) - self.period.time_at(self.frames))
        self.frames += 1

    def validate(self) -> bool:
        """Check finite state, wheels that follow their commands, and completed simulation time.

        Returns:
            Whether the measured workload meets its acceptance criteria.
        """
        return bool(
            self.frames > 0
            and all(np.isfinite(value).all() for value in self.state)
            and np.all(self.wheel_velocities[:, 1] > 0.0)
            and np.all(np.abs(self.wheel_velocities[:, 0]) < MAX_LEFT_WHEEL_SPEED)
            and self.control_steps == self.frames
            and self.simulation.current_time - self.initial_time == self.period.time_at(self.frames)
        )

    def teardown(self) -> None:
        """Close the simulation with its participants, then the owned stage."""
        self.resources.close()


def main() -> None:
    """Run the workload and fail when its result is invalid.

    Raises:
        RuntimeError: The benchmark result reports an invalid status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output")
    parser.add_argument("--num-robots", type=int, default=1)
    parser.add_argument("--physics-device", choices=("cpu", "gpu"), default="cpu")
    parser.add_argument("--time-step", type=float, default=0.005)
    parser.add_argument("--warmup-frames", type=int, default=100)
    parser.add_argument("--measured-frames", "--num-frames", type=int, default=1000)
    parser.add_argument("--benchmark-id", default=BENCHMARK_ID, help="Result identity for CI benchmark variants")
    args = parser.parse_args()
    workflow = benchmark.workflow(
        args.benchmark_id,
        metrics=("simulation",),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="fetched",
        resources=("cpu", "gpu"),
    )(Workload)
    parameters = {"num_robots": args.num_robots, "time_step": args.time_step, "physics_device": args.physics_device}
    result = benchmark.run(workflow, parameters=parameters, output=args.output)
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
