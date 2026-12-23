# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Step a 30 Hz controller in a second process, controller.py, served by this host process with a 60 Hz producer."""

from __future__ import annotations

import subprocess
import sys
import threading
from collections.abc import Generator
from contextlib import ExitStack
from pathlib import Path

from isaacsim.common.interfaces import ISimulationView
from isaacsim.context.local import make_local_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

SIMULATION_ID = "multiprocess"


def produce(view: ISimulationView) -> Generator[int, None, None]:
    """Count activations and write the count as the observation; the simulation runs this on its own worker.

    Args:
        view: The producer's view, valid during each activation.

    Yields:
        The number of activations so far.
    """
    count = 0
    while True:
        count += 1
        view.write("/Sensor", "observation", [count])
        yield count


def main() -> None:
    """Own the stage and the run, run a 60 Hz producer, and serve the controller to its process.

    Raises:
        StatusError: The run failed, for example because the producer raised or the controller's process exited early.
        RuntimeError: The controller's process failed after the run.
    """
    with ExitStack() as cleanup:
        local_context = make_local_context()
        local_context.create()
        cleanup.callback(local_context.close)
        local_context.define_prim(["/Sensor", "/Controller"], "Xform")
        local_context.finalize()
        simulation = make_simulation(local_context.stage_id)
        cleanup.enter_context(simulation)
        simulation.create()
        producer = PythonParticipant(produce, rate=RationalRate(60))
        simulation.attach_participant("producer", producer, position=1)
        # The controller is attached here like any participant, but steps in another process.
        simulation.attach_participant("controller", position=2)

        # Serve the run to other processes over gRPC, on a free loopback port. The host binds each remote participant
        # on its first request.
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID,
            [listener],
            bind_participant=simulation.endpoint_binder(RationalRate(30)),
        )
        with SimulationServer.start(simulation, local_context, config):
            # Start the controller's process, which reaches the server on this machine's loopback address.
            controller = Path(__file__).with_name("controller.py")
            participant = subprocess.Popen([sys.executable, str(controller), f"127.0.0.1:{listener.port}"])

            # A controller process that exits early, for example one that cannot start, fails the run instead of
            # stalling it.
            def watch() -> None:
                if participant.wait() != 0:
                    simulation.fail("The controller's process failed")

            watcher = threading.Thread(target=watch, name="watch")
            watcher.start()
            try:
                # The run waits for the controller's process at every one of its activations.
                simulation.step(100_000_000)
            finally:
                simulation.stop()
                watcher.join()
            if participant.returncode != 0:
                raise RuntimeError("The controller's process failed")
        # The context reads one value per prim in a column of one.
        print(f"final command={int(local_context.read('/Controller', 'command').numpy().ravel()[0])}")
        print(f"producer={producer.value} activations")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
