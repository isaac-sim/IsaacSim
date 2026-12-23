<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Physics in its own process (python)

Run PhysX in a second process while a host process owns the stage and the run. A cube falls from
2 m; the host reads its height after each 100 ms step.

| Process | File | Component | Scheduling | Work |
| --- | --- | --- | --- | --- |
| Host | `main.py` | Simulation owner | Steps 100 ms at a time | Serve physics, and read `/Cube.omni:fabric:worldMatrix`. |
| Physics | `physics.py` | PhysX | 60 Hz, decided by the host | Integrate the cube on its own copy of the stage and send its pose. |

`scene.py` holds what both processes share: the simulation's identifier and the scene.

## Host

The host opens the scene and attaches physics as an application participant with
`initialization=True`: physics runs elsewhere, and its initialization activation publishes its
initial state before time zero. A `SimulationServer` serves the run through the host's context, and
answers the reads of contexts that join the run from that context. Its `bind_participant`, from
`simulation.endpoint_binder(rate)`, binds physics at the rate the host chooses, here 60 Hz. The host
listens with a `GrpcListener` from `isaacsim.transport.grpc` on a free loopback port and starts
`physics.py` with the address the listener bound, then steps the run and reads the cube. A watcher
thread fails the run if the physics process exits with an error.

## Physics

`physics.py` connects to the host with a `GrpcConnection` from `isaacsim.transport.grpc`.
It creates a `RemoteContext` from `isaacsim.context.remote` and authors the same scene as
the host. Prim paths and initial values must match. After `finalize()`, the physics process
has its own copy of the stage.

The joined simulation, `context.simulation`, provides the same API as the `Simulation` that
`make_simulation()` returns on the host. The call to
`attach_participant("physics", make_physics(), position=1)` must match the host's binding.

PhysX runs on a worker thread in the physics process. At each step, it sends updated
attributes to the host. For example, the host uses the cube's local transform to compute
its world matrix. The call to `simulation.wait()` returns when the host ends the run.
