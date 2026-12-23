# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Serve a simulation that accepts run commands, and drive its run from a joined simulation without participants."""

import threading

from isaacsim.common.interfaces import SimulationState
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, SimulationView, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig


def produce(view: SimulationView) -> None:
    """Step the participant's view until the run ends.

    Args:
        view: The participant's simulation view.
    """
    while view.step():
        pass


stage = make_usd_context(Backend.OVSTAGE)
stage.create()
host = make_simulation(stage.stage_id)
host.create()
host.attach_participant("producer", position=1)
view = host.bind_view(SimulationViewContext("producer", rate=RationalRate(60)))
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
server = SimulationServer.start(host, context, SimulationServerConfig("sim", [listener], accept_control=True))
worker = threading.Thread(target=produce, args=(view,))
worker.start()
try:
    address = f"127.0.0.1:{listener.port}"
    # isort: off
    # [start-control]
    from isaacsim.context.remote import make_remote_context
    from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

    connection = GrpcConnection.create(GrpcConnectionConfig(address))
    controller = make_remote_context(connection, "sim").simulation
    controller.create()
    controller.step(100_000_000)
    controller.play()
    controller.pause()
    controller.stop()
    controller.close()
    # [end-control]
    # isort: on
    host_state = host.state
finally:
    host.stop()
    worker.join()
    server.shutdown()
    host.close()
    context.close()
    stage.close()

# The controller's stop ended the host's run normally.
assert host_state == SimulationState.COMPLETED, host_state
