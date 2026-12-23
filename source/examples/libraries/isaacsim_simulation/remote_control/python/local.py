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

"""Run controller.py's code in one process: this script is the host, with no server and no second process."""

from __future__ import annotations

# PhysX is loaded before the stage is built, so the stage holds the physics data PhysX reads from the start. Loaded
# after `finalize`, PhysX repopulates the physics attributes it reads at the first step, which resets physics edits
# made before it, such as gravity or a mass; rendering data, such as visibility, keeps its edits. `drive` is the
# controller's code; importing it also loads the gRPC client, which this process does not use.
import isaacsim.physics_engines.physx  # noqa: F401
from controller import drive
from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import RationalRate, make_simulation
from scene import SCENE


def main() -> None:
    """Build the cube's run as main.py does, drive it with controller.py's code, then close it."""
    # The host's local context authors the scene with OpenUSD; `finalize` loads it into the stage the run uses.
    context = make_local_context()
    context.create_from_string(SCENE)
    try:
        context.finalize()
        simulation = make_simulation(context.stage_id)
        try:
            simulation.create()
            physics_config = PhysicsConfig()
            physics_config.rate = RationalRate(60)
            # The simulation closes PhysX with its other participants.
            simulation.attach_participant("physics", make_physics(physics_config), position=1)

            # The same code that controller.py runs over a remote context, here over the host's own context.
            drive(context, simulation)
        finally:
            # The simulation uses the stage until it is closed, so it closes first.
            simulation.close()
    finally:
        context.close()
    print("Controller finished.", flush=True)


if __name__ == "__main__":
    main()
