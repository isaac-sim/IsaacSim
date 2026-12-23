<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Serve a simulation through multiple gRPC listeners

Serve one run through two gRPC listeners on two ports. A controller process steps a 30 Hz
participant through one listener, and a run-control process steps and stops the run through the
other. There is no physics or GPU.

| Process | Listener | Work |
| --- | --- | --- |
| Host | Both | Run a 60 Hz producer that writes `/Sensor.observation`, and serve the run. |
| Controller | Participants | Read the observation and write `/Controller.command = observation * 10` at 30 Hz. |
| Run control | Control | Step the run to 100 ms, then stop it. |

## Host

The host authors the stage, creates the simulation, attaches the producer and the controller, and
creates two `GrpcListener`s from `isaacsim.transport.grpc`, each on a free loopback port. One
`SimulationServer`, which also takes the host's local context, serves both: `SimulationServerConfig`
takes the list of listeners, a
`bind_participant` callable made by `simulation.endpoint_binder(rate)`, and `accept_control=True`.

Every listener of a server serves the same run. The server binds the controller once, whichever
listener its requests arrive on, and applies run commands from every listener as one sequence, so a
pause through one listener holds the run for commands through the other. Two `SimulationServer`s of
one simulation would not: each binds participants and keeps its own run-control state, so the first
to see a participant owns it, and their run commands are not ordered against each other. Use one
server with several listeners instead.

The host starts both processes and waits for the run to end with `simulation.wait()`; it never steps
the run itself. A watcher thread per process fails the run if that process exits with an error.

## Controller

`controller.py <host:port>` connects a `RemoteExecutionEndpoint` over a `GrpcConnection` to the
participant listener and steps the controller with `SimulationView`, as in the multiprocess example
(`simulation.multiprocess.python`).

## Run control

`run_control.py <host:port>` joins the run through the control listener with a `RemoteContext`
without a stage or participants, so its `step_to()` and `stop()` go to the host. `step_to()` returns
once the run reaches 100 ms, which needs the controller's activations through the other listener.

## Limits

The listeners use unencrypted connections; listen on a loopback address unless the network is
trusted, and set `SimulationServerConfig.access_token` to keep out clients that do not know it. The
token applies to every listener of a server. Each listener has its own threads, so a read that waits
for the run holds a thread of the listener it arrived on. A process sends all its calls through one
connection, so each process uses one listener.
