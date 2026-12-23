# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Serve one run through two gRPC listeners: a controller process steps on one, a run-control process on the other."""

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

SIMULATION_ID = "multi_transport"
HERE = Path(__file__).parent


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
    """Own the stage and the run, and serve it through two listeners until the run-control process stops it.

    Raises:
        StatusError: The run failed, for example because a process exited early.
        RuntimeError: A process failed after the run.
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

        # One server, two listeners. Each listener is its own gRPC server on its own port, and could listen on its own
        # network interface, but both feed the same server: it binds the controller once, whichever listener its
        # requests arrive on, and applies run commands from either listener as one sequence. Two servers for one
        # simulation would each bind and control it on their own.
        participants = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        control = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID,
            [participants, control],
            bind_participant=simulation.endpoint_binder(RationalRate(30)),
            accept_control=True,
        )
        with SimulationServer.start(simulation, local_context, config):
            commands = {
                "controller": [sys.executable, str(HERE / "controller.py"), f"127.0.0.1:{participants.port}"],
                "run control": [sys.executable, str(HERE / "run_control.py"), f"127.0.0.1:{control.port}"],
            }
            processes: dict[str, subprocess.Popen] = {}
            watchers: list[threading.Thread] = []

            # A process that exits early fails the run, instead of leaving it waiting for that process forever.
            def watch(name: str, process: subprocess.Popen) -> None:
                if process.wait() != 0:
                    simulation.fail(f"The {name} process failed")

            try:
                for name, command in commands.items():
                    process = processes[name] = subprocess.Popen(command)
                    watcher = threading.Thread(target=watch, args=(name, process))
                    watcher.start()
                    watchers.append(watcher)
                # This process never steps: the run-control process steps the run and stops it, which this waits for.
                simulation.wait()
            finally:
                simulation.stop()
                for watcher in watchers:
                    watcher.join()
            failed = [name for name, process in processes.items() if process.returncode != 0]
            if failed:
                raise RuntimeError(f"The {' and '.join(failed)} process failed")
        # The context reads one value per prim in a column of one.
        print(f"final command={int(local_context.read('/Controller', 'command').numpy().ravel()[0])}")
        print(f"producer={producer.value} activations")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
