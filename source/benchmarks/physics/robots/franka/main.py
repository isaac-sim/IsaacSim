# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark environments of two Franka arms and falling cubes with standalone OvPhysX."""

from __future__ import annotations

import argparse
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.client.prims import Xform
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import Articulation, ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path

BENCHMARK_ID = "benchmarks.physics.robots.franka"
ROBOT_ASSET = "Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda"
MAX_IN_LINE = 10
ENV_SPACING = 5.0
ROBOT_OFFSETS = {"Franka_1": [0.0, 2.0, 0.0], "Franka_2": [0.0, -2.0, 0.0]}
CUBES = {"Cube_1": (0.5, [0.0, 0.0, 1.0]), "Cube_2": (0.1, [0.0, 0.0, 3.0])}


class Workload:
    """Command random joint targets on every arm, then complete one physics step.

    Args:
        num_envs: Number of environments to simulate.
        time_step: Simulated seconds per physics step.
        physics_device: CPU or GPU dynamics backend.
        record_stage_inputs: Whether the simulation writes stage input records for renderers.
    """

    def __init__(
        self,
        num_envs: int = 1,
        time_step: float = 0.005,
        physics_device: str = "cpu",
        record_stage_inputs: bool = True,
    ) -> None:
        self.num_envs = num_envs
        self.time_step = time_step
        self.physics_device = physics_device
        self.record_stage_inputs = record_stage_inputs
        self.rate = RationalRate.from_hz(1.0 / time_step)
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.frames = 0
        self.control_steps = 0

    def setup(self) -> None:
        """Author the environments, attach physics and control, and complete time zero."""
        asset_root = get_asset_root_path()
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        stage = Stage(context)
        stage.define_prim("/World")
        GroundPlane.define(context, "/World/Ground", sizes=200.0)
        scene = PhysxScene.define(context, "/World/PhysicsScene")
        scene.set_gravities([0.0, 0.0, -9.81])
        scene.set_enabled_gpu_dynamics(self.physics_device == "gpu")
        scene.set_broadphase_types("GPU" if self.physics_device == "gpu" else "MBP")
        origins = [
            np.array([ENV_SPACING * (index % MAX_IN_LINE), -ENV_SPACING * (index // MAX_IN_LINE), 0.0])
            for index in range(self.num_envs)
        ]
        robot_paths, robot_positions = [], []
        for index, origin in enumerate(origins):
            for name, (size, offset) in CUBES.items():
                path = f"/World/env_{index}/{name}"
                Cube.define(context, path, sizes=size).set_local_poses(translations=(origin + offset).tolist())
                ColliderBody.apply(context, path)
                RigidBody.apply(context, path)
            for name, offset in ROBOT_OFFSETS.items():
                robot_paths.append(f"/World/env_{index}/{name}")
                robot_positions.append((origin + offset).tolist())
                stage.add_reference(f"{asset_root}/{ROBOT_ASSET}", robot_paths[-1])
        # Move the authored stage to OVStage, which loads the assets and the physics participant simulates.
        context.finalize()
        Xform(context, robot_paths).set_world_poses(positions=robot_positions, orientations=[0.0, 0.0, 0.0, 1.0])
        physics_config = PhysicsConfig()
        physics_config.rate = self.rate
        # Nothing renders, so physics does not publish poses to the stage; the client reads take engine state.
        physics_config.publish_transforms = False
        self.simulation = self.resources.enter_context(
            make_simulation(context.stage_id, record_stage_inputs=self.record_stage_inputs)
        )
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
        """Command random joint targets before every physics step and read the state after it.

        Args:
            context: Finalized scene context used by the physics clients.
            robot_paths: Robot prims, which carry the articulation root.

        Yields:
            Control to the next physics step.
        """
        robots = Articulation(context, robot_paths)
        rng = np.random.default_rng(0)
        shape = (len(robot_paths), robots.num_dofs)
        while True:
            command = rng.standard_normal(shape).astype(np.float32)
            robots.set_dof_position_targets(command)
            yield
            translations, orientations = robots.get_world_poses()
            self.state = (
                robots.get_dof_positions().numpy(),
                robots.get_dof_velocities().numpy(),
                translations.numpy(),
                orientations.numpy(),
            )
            self.received = np.allclose(robots.get_dof_position_targets().numpy(), command)
            self.control_steps += 1

    def run(self) -> None:
        """Finish one physics step and read its state on the host."""
        self.simulation.step(self.period.time_at(self.frames + 1) - self.period.time_at(self.frames))
        self.frames += 1

    def validate(self) -> bool:
        """Check finite state, the received joint targets, and completed simulation time.

        Returns:
            Whether the measured workload meets its acceptance criteria.
        """
        return bool(
            self.frames > 0
            and all(np.isfinite(value).all() for value in self.state)
            and self.received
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
    parser.add_argument("--num-envs", type=int, default=1)
    parser.add_argument("--physics-device", choices=("cpu", "gpu"), default="cpu")
    parser.add_argument(
        "--record-stage-inputs",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Write stage input records that renderers use for incremental updates.",
    )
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
    parameters = {
        "num_envs": args.num_envs,
        "time_step": args.time_step,
        "physics_device": args.physics_device,
        "record_stage_inputs": args.record_stage_inputs,
    }
    result = benchmark.run(workflow, parameters=parameters, output=args.output)
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
