# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The physics process: join the benchmark's simulation and run PhysX in it until the benchmark's run ends."""

from __future__ import annotations

import argparse
from contextlib import closing

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import RationalRate
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import HEIGHT, POSITIONS, SIMULATION_ID, WIDTH, scene_root_layer


def main() -> None:
    """Open the pyramid scene, join the benchmark's simulation, and run PhysX as the physics participant it serves."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the benchmark process's simulation server.")
    parser.add_argument("--physics-device", choices=("cpu", "gpu"), required=True)
    parser.add_argument("--hierarchy-computation-model", choices=("auto", "cpu", "gpu"), default="auto")
    parser.add_argument("--chase-camera", action="store_true", help="Keep the scene's camera on the projectile.")
    parser.add_argument("--kinematic-sphere", action="store_true", help="Keep the scene's kinematic animated sphere.")
    parser.add_argument("--time-step", type=float, required=True, help="Simulated seconds per step.")
    args = parser.parse_args()
    # The physics process needs no render-product resolution; it deactivates the same prims as the benchmark process.
    layer = scene_root_layer(args.physics_device, WIDTH, HEIGHT, args.chase_camera, args.kinematic_sphere)

    physics_config = PhysicsConfig()
    physics_config.rate = RationalRate.from_hz(1.0 / args.time_step)
    physics_config.hierarchy_computation_model = args.hierarchy_computation_model
    with closing(make_physics(physics_config)) as physics:
        # The context of a joining process: it joins the benchmark's simulation as it is made.
        context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(args.address)), SIMULATION_ID)
        with closing(context):
            context.create_from_string(layer.ExportToString())
            # PhysX runs on the stage that finalize() makes in this process.
            context.finalize()
            simulation = context.simulation
            simulation.create()
            simulation.attach_participant("physics", physics, position=POSITIONS["physics"])
            simulation.wait()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
