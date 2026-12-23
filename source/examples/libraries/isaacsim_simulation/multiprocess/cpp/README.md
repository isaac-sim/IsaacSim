<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Multiprocess orchestration (cpp)

Run a 60 Hz producer in a host process and a 30 Hz controller in a second process. The host owns
the stage and the run. The controller steps through the same `SimulationView` API an in-process
component uses. There is no physics or GPU.

| Process | Component | Scheduling | Work |
| --- | --- | --- | --- |
| Host | Producer | 60 Hz | Write `/Sensor.observation`, counting its activations. |
| Participant | Controller | 30 Hz, decided by the host | Read the observation and write `/Controller.command = observation * 10`. |

## Host

The host authors the stage, creates the simulation, and attaches both participants, as in the
multirate example (`simulation.multirate.cpp`). Attaching the controller does not say where it
runs.

The host creates a shared `LocalContext` with `makeLocalContext()`. The `SimulationServer` uses
this context to serve data to other processes. Add a `GrpcListener` to
`SimulationServerConfig::listeners`. After the server starts, `getPort()` returns the
loopback port the listener selected.

The host chooses the controller's rate. Like `makeSimulation`, `makeEndpointBinder(simulation, rate)`
returns a `Result`. Assign its value to `SimulationServerConfig::bindParticipant` to bind the
remote participant at that rate on its first request.

The host then starts the controller's process, steps its own producer, and advances the run with
`simulation->step(Duration)`. The run waits for the controller at each of its activations, wherever
it runs. After the run, the host reads the result through its context. A context reads a number per
prim as a column, `(prims, 1)`, where the controller's view reads one value per prim, so the example
takes the single value of either with `item<int>()`.

## Participant

The participant process connects a `RemoteExecutionEndpoint` to the host over a `GrpcConnection` of
`isaacsim::transport::grpc` to the host's address, naming the simulation and the participant the
host attached. `SimulationView::create(endpoint)` makes the view.
Its first `step()` waits for the run to start and receives the binding the host chose. The loop is
the same as an in-process component's: read the activation's input, write its output, and step. The
loop ends when the host stops the run.

The example starts the participant as a second copy of itself. To run the controller on another
machine, start `simulation_multiprocess --participant <host:port>` there, and serve the host on an
address that machine can reach.

## Limits

The `GrpcListener` uses an unencrypted connection; listen on a loopback address unless the network
is trusted, and set `SimulationServerConfig::accessToken` to keep out clients that do not know it. A
remote participant reads and writes attribute values of its activation; prim edits and reads
at other times are not supported. It has no initialization activation, so its first step publishes
no output.
