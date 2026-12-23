# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark articulation state reads with completed physics and state readback."""

from __future__ import annotations

import argparse
import math
import posixpath
from collections.abc import Iterator
from contextlib import ExitStack, closing

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import warp as wp
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.prims.physics_scenes import PhysxScene
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.performance.benchmarking import benchmark
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import Period, PythonParticipant, RationalRate, make_simulation
from isaacsim.storage.native import get_asset_root_path

DEFAULT_ASSET = posixpath.join(
    get_asset_root_path(), "Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd"
)


class Workload:
    """Run one physics frame and read public entity state.

    Args:
        time_step: Simulated seconds per frame.
        physics_device: CPU or GPU dynamics.
        asset: SimpleArticulation USD asset URL.
    """

    def __init__(self, time_step: float = 0.005, physics_device: str = "cpu", asset: str = DEFAULT_ASSET) -> None:
        if not math.isfinite(time_step) or time_step <= 0:
            raise ValueError("time_step must be finite and positive")
        self.time_step = time_step
        self.physics_device = physics_device
        self.rate = RationalRate.from_hz(1.0 / time_step)
        self.period = Period(self.rate)
        self.resources = ExitStack()
        self.frames = 0
        self.control_steps = 0
        self.asset = asset

    def setup(self) -> None:
        """Create the scene, attach physics and control, and complete time zero."""
        context = self.resources.enter_context(closing(make_local_context()))
        context.create()
        scene = PhysxScene.define(context, "/World/PhysicsScene")
        scene.set_gravities([0.0, 0.0, -9.81])
        scene.set_enabled_gpu_dynamics(self.physics_device == "gpu")
        scene.set_broadphase_types("GPU" if self.physics_device == "gpu" else "MBP")
        # The asset's default prim is the articulation. OVStage resolves the remote asset once finalize() moves the
        # stage there.
        Stage(context).add_reference(self.asset, "/Articulation")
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
        """Drive both DOFs at a constant rate, then read their state after every physics step.

        Args:
            context: Finalized scene context used by the physics clients.

        Yields:
            Control to the next physics step.
        """
        body = Articulation(context, "/Articulation")
        count = len(body.dof_names)
        targets = np.zeros((1, count), dtype=np.float32)
        for name in ("RevoluteJoint", "PrismaticJoint"):
            targets[0, body.dof_names.index(name)] = 0.5
        body.set_dof_gains(
            stiffnesses=wp.array(np.zeros((1, count), dtype=np.float32), device="cpu"),
            dampings=wp.array(np.full((1, count), 1e6, dtype=np.float32), device="cpu"),
        )
        body.set_dof_velocity_targets(wp.array(targets, device="cpu"))
        self.initial = body.get_dof_positions().numpy().copy()
        while True:
            yield
            self.state = (
                body.get_dof_positions().numpy(),
                body.get_dof_velocities().numpy(),
                body.get_dof_projected_joint_forces().numpy(),
            )
            self.control_steps += 1

    def run(self) -> None:
        """Finish one physics step and read its state on the host."""
        self.simulation.step(self.period.time_at(self.frames + 1) - self.period.time_at(self.frames))
        self.frames += 1

    def validate(self) -> bool:
        """Check finite state, actual motion, and completed simulation time."""
        return bool(
            self.frames > 0
            and all(np.isfinite(value).all() for value in self.state)
            and np.linalg.norm(self.state[0] - self.initial) > 1e-7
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
    parser.add_argument("--physics-device", choices=("cpu", "gpu"), default="cpu")
    parser.add_argument("--time-step", type=float, default=0.005)
    parser.add_argument("--warmup-frames", type=int, default=100)
    parser.add_argument("--measured-frames", type=int, default=1000)
    args = parser.parse_args()
    parameters = {"time_step": args.time_step, "physics_device": args.physics_device}
    workflow = benchmark.workflow(
        "benchmarks.physics.entities.joint_state",
        metrics=("simulation",),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="fetched",
        resources=("cpu", "gpu"),
    )(Workload)
    result = benchmark.run(workflow, parameters=parameters, output=args.output)
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
