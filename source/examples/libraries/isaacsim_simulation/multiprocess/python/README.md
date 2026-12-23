<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Multiprocess orchestration (python)

Run a 60 Hz producer in a host process and a 30 Hz controller in a second process. The host owns
the stage and the run. The controller steps through the same `SimulationView` API an in-process
component uses. There is no physics or GPU.

| Process | Component | Scheduling | Work |
| --- | --- | --- | --- |
| Host | Producer | 60 Hz | Write `/Sensor.observation`, counting its activations. |
| Participant | Controller | 30 Hz, decided by the host | Read the observation and write `/Controller.command = observation * 10`. |

## Host

The host authors the stage, creates the simulation, and attaches both participants. The producer is
a `PythonParticipant`: a generator that the simulation runs once per activation on its own worker,
so the host needs no thread for it. The controller is attached as an application participant, as in
the multirate example (`simulation.multirate.python`); attaching it does not say where it runs.

The `SimulationServer` from `isaacsim.server.simulation` uses the host's local context to
serve data to other processes. The listener list in `SimulationServerConfig` contains one
`GrpcListener` from `isaacsim.transport.grpc`. After the server starts, the listener's
`port` property reports the loopback port it selected.

The host chooses the controller's rate. Set `bind_participant` in `SimulationServerConfig` to
the function that `simulation.endpoint_binder(rate)` returns. The server calls this function
on the remote participant's first request to bind it at that rate.

The host then starts the controller's process and advances the run with `simulation.step()`. The run
waits for the controller at each of its activations, wherever it runs. A small watcher thread fails
the run if the controller's process exits with an error, instead of waiting for it. After the run,
the host reads the result through its context, which reads a number per prim as a column,
`(prims, 1)`.

## Participant

The participant process connects a `RemoteExecutionEndpoint` to the host over a `GrpcConnection` from
`isaacsim.transport.grpc` to the host's address, naming the simulation and the participant the host
attached. `SimulationView.create(endpoint)` makes the view.
Its first `step()` waits for the run to start and receives the binding the host chose. The loop is
the same as an in-process component's: read the activation's input, write its output, and step. The
loop ends when the host stops the run. On an error, the participant reports it with
`endpoint.participant_failed()`, which fails the run at once.

The host is `main.py`; the controller's process is `controller.py`, which the host starts with the
server's address. To run the controller on another machine, run `controller.py <host:port>` there,
and serve the host on an address that machine can reach.

## Limits

The `GrpcListener` uses an unencrypted connection; listen on a loopback address unless the network
is trusted, and set `SimulationServerConfig.access_token` to keep out clients that do not know it. A
remote participant reads and writes attribute values of its activation; prim edits and reads at
other times are not supported. It has no initialization activation, so its first step publishes no
output. A remote participant learns that an output is invalid at its next `step()`, which discards
the activation's outputs.
