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

"""The physics process: join the host's simulation and run PhysX in it until the host's run ends."""

from __future__ import annotations

import argparse
import contextlib

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import make_physics
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import SCENE, SIMULATION_ID


def main() -> None:
    """Author the host's scene, join its simulation, and run PhysX as the participant the host serves."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the host's simulation server.")
    arguments = parser.parse_args()

    # The context of a joining process: it joins the host's simulation as it is made.
    context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(arguments.address)), SIMULATION_ID)
    with contextlib.closing(context):
        context.create_from_string(SCENE)
        # PhysX runs on the stage that finalize() makes in this process.
        context.finalize()
        # The same Simulation API as in the host's process, over the host's run.
        simulation = context.simulation
        simulation.create()
        # Attached as the host attached it; the host's binding is checked when physics first takes part.
        simulation.attach_participant("physics", make_physics(), position=1)
        # Physics steps on its own worker; this process only waits for the host's run to end.
        simulation.wait()
    print("Physics process finished.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
