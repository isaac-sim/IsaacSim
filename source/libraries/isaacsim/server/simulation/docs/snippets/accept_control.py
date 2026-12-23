# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Serve a simulation whose run another process may play, pause, step and stop."""

# [start-accept]
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

stage = make_usd_context(Backend.OVSTAGE)
stage.create()
simulation = make_simulation(stage.stage_id)
simulation.create()
# The host's context over the stage serves the run's data.
context = make_local_context(stage.stage_id, Backend.OVSTAGE)

listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
server = SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener], accept_control=True))

port = listener.port
server.shutdown()
simulation.close()
context.close()
stage.close()

assert port > 0, port
# [end-accept]
