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

"""The physics process: join the viewer's simulation and run PhysX in it until the viewer's run ends."""

from __future__ import annotations

import argparse
from contextlib import closing

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import RATE, SIMULATION_ID, author_scene


def main() -> None:
    """Author the viewer's scene, join its simulation, and run PhysX as the participant it serves."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the viewer process's simulation server.")
    arguments = parser.parse_args()

    # The context of a joining process: it joins the viewer's simulation as it is made.
    context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(arguments.address)), SIMULATION_ID)
    context.create()
    with closing(context):
        author_scene(context)
        # PhysX runs on the stage that finalize() makes in this process.
        context.finalize()
        simulation = context.simulation
        simulation.create()
        physics_config = PhysicsConfig()
        physics_config.rate = RATE
        # Attached as the viewer's process attached it, which checks it against that binding.
        simulation.attach_participant("physics", make_physics(physics_config), position=2)
        simulation.wait()
    print("Physics process finished.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
