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

"""Run PhysX in its own process: the host owns the run and reads a falling cube, which physics.py moves."""

from __future__ import annotations

import subprocess
import sys
import threading
from contextlib import ExitStack
from pathlib import Path

from isaacsim.context.local import make_local_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from scene import SCENE, SIMULATION_ID


def main() -> None:
    """Own the stage and the run, serve physics to its process, and read the cube after each step.

    Raises:
        StatusError: The run failed, for example because the physics process exited early.
        RuntimeError: The physics process failed after the run.
    """
    with ExitStack() as cleanup:
        context = make_local_context()
        context.create_from_string(SCENE)
        cleanup.callback(context.close)
        context.finalize()
        simulation = make_simulation(context.stage_id)
        cleanup.enter_context(simulation)
        simulation.create()
        # Physics runs in another process. Its initialization activation publishes its initial state before time zero.
        simulation.attach_participant("physics", position=1, initialization=True)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID,
            [listener],
            bind_participant=simulation.endpoint_binder(RationalRate(60)),
        )
        # The host's context also serves the reads of the contexts that join it.
        server = SimulationServer.start(simulation, context, config)
        cleanup.enter_context(server)
        # Start the physics process, which joins through the server on this machine's loopback address.
        physics = Path(__file__).with_name("physics.py")
        participant = subprocess.Popen([sys.executable, str(physics), f"127.0.0.1:{listener.port}"])

        # A physics process that exits early fails the run instead of stalling it.
        def watch() -> None:
            if participant.wait() != 0:
                simulation.fail("The physics process failed")

        watcher = threading.Thread(target=watch, name="watch")
        watcher.start()
        try:
            for step in range(1, 6):
                simulation.step(100_000_000)
                matrix = context.read("/Cube", "omni:fabric:worldMatrix").numpy().reshape(16)
                print(f"{step * 100} ms: cube height={matrix[14]:.4f} m", flush=True)
        finally:
            # A physics process that never joined the run does not see it end, so it is stopped after a while.
            simulation.stop()
            watcher.join(timeout=60.0)
            if watcher.is_alive():
                participant.kill()
                watcher.join()
        if participant.returncode != 0:
            raise RuntimeError("The physics process failed")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
