# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Serve a participant over World State and step it through a remote endpoint."""

# The documentation runs the participant in its own process; this program runs it on a thread over loopback gRPC.

from __future__ import annotations

import threading
from collections.abc import Generator

from isaacsim.common.interfaces import ISimulationView
from isaacsim.context import usd
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation

stage = usd.make_usd_context(usd.Backend.OVSTAGE)
stage.create()
stage.define_prim("/Sensor", "Xform")
stage.define_prim("/Controller", "Xform")
simulation = make_simulation(stage.stage_id)
simulation.create()


def produce(view: ISimulationView) -> Generator[None, None, None]:
    """Publish a count that increases at each 60 Hz activation."""
    count = 0
    while True:
        count += 1
        view.write("/Sensor", "observation", [count])
        yield


simulation.attach_participant("producer", PythonParticipant(produce, rate=RationalRate(60)), position=1)
activations = []
failures = []


def run_controller(address: str) -> None:
    """Run the controller, and fail the simulation if the controller raises."""
    try:
        step_controller(address)
    except Exception as error:
        # Fail the run so the host's step() returns instead of waiting for this participant.
        failures.append(error)
        simulation.fail(f"controller failed: {error}")


def step_controller(address: str) -> None:
    """Connect to the server at ``address`` and write a command from each observation until the run ends."""
    # [start-participant]
    from isaacsim.context.remote import RemoteExecutionEndpoint, RemoteExecutionEndpointConfig
    from isaacsim.simulation import SimulationView
    from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

    connection = GrpcConnection.create(GrpcConnectionConfig(address))
    endpoint = RemoteExecutionEndpoint.connect(RemoteExecutionEndpointConfig(connection, "sim", "controller"))
    controller = SimulationView.create(endpoint)
    while controller.step():
        observation = controller.read("/Sensor", "observation")
        controller.write("/Controller", "command", [int(observation.numpy()[0]) * 10])
        # [end-participant]
        activations.append(controller.current_time)


# [start-serve]
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

simulation.attach_participant("controller", position=2)
# The host's context over the stage serves the run's data.
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
config = SimulationServerConfig(
    "sim",
    [listener],
    bind_participant=simulation.endpoint_binder(RationalRate(30)),
)
with SimulationServer.start(simulation, context, config) as server:
    address = f"127.0.0.1:{listener.port}"
    # start the participant's process, then run the simulation
    # [end-serve]
    participant = threading.Thread(target=run_controller, args=(address,))
    participant.start()
    try:
        simulation.step(100_000_000)
    finally:
        simulation.stop()
        participant.join()

assert not failures, failures
# The 30 Hz controller ran at 0, 33.3, 66.7 and 100 ms. At 100 ms it read the producer's seventh observation.
assert len(activations) == 4, activations
# The host reads the result through its context, one value per prim in a column of one.
assert context.read("/Controller", "command").numpy().ravel().tolist() == [70]
# The binder closes over this module's globals, so release the config before interpreter shutdown.
del config, server
simulation.close()
context.close()
stage.close()
