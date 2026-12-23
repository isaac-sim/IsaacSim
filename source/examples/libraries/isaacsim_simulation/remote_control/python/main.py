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

"""Serve a falling cube so controller.py can edit its attributes and control the physics run."""

from __future__ import annotations

import subprocess
import sys
import threading
from contextlib import ExitStack
from pathlib import Path

# PhysX is loaded before the stage is built, so the stage holds the physics data PhysX reads from the start, and
# physics edits made before the first step, such as gravity or a mass, are not reset when the run first starts.
import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from scene import SCENE, SIMULATION_ID


def main() -> None:
    """Simulate the cube with PhysX, serve the run to the controller's process, and wait until it stops the run.

    Raises:
        StatusError: The run failed, for example because the controller's process failed.
    """
    with ExitStack() as cleanup:
        context = make_local_context()
        context.create_from_string(SCENE)
        cleanup.callback(context.close)
        context.finalize()
        simulation = make_simulation(context.stage_id)
        cleanup.enter_context(simulation)
        simulation.create()
        physics_config = PhysicsConfig()
        physics_config.rate = RationalRate(60)
        # The simulation closes PhysX with its other participants.
        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        # This process never steps the run itself: the server accepts control commands, which another process sends.
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(SIMULATION_ID, [listener], accept_control=True)
        server = SimulationServer.start(simulation, context, config)
        cleanup.enter_context(server)
        controller = Path(__file__).with_name("controller.py")
        process = subprocess.Popen([sys.executable, str(controller), f"127.0.0.1:{listener.port}"])

        # The run ends when the controller stops it; a controller that exits first ends it here instead.
        def watch() -> None:
            if process.wait() != 0:
                simulation.fail("The controller's process failed")
            else:
                simulation.stop()

        watcher = threading.Thread(target=watch, name="watch")
        watcher.start()
        try:
            simulation.wait()
        finally:
            watcher.join(timeout=60.0)
            if watcher.is_alive():
                process.kill()
                watcher.join()
        print(f"Physics server finished at {simulation.current_time} ns: {simulation.state.name}.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
