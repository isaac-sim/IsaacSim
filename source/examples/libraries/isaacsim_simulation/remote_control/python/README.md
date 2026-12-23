<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Control a simulation from another process (python)

Control a PhysX simulation from a second process. The server simulates a cube falling from
2 m. Only the controller advances the simulation. It steps, plays, pauses, and stops the run,
reads the cube's height after each command, and changes its visibility and color.
For comparison, run the same controller and simulation in one process.

| Process | File | Component | Work |
| --- | --- | --- | --- |
| Physics server | `main.py` | Simulation owner, PhysX | Simulate the cube, and accept control commands. |
| Controller | `controller.py` | Joined simulation, no stage | Read and write cube attributes, and control the run. |
| Single process | `local.py` | Simulation owner, PhysX | Run the controller's code over the host's own context. |

`scene.py` holds the scene and the simulation's identifier that the three scripts share.

## Physics server

The server loads PhysX before building the stage and attaches it as a 60 Hz participant.
If you load PhysX after finalizing the stage, the first step resets earlier edits to
physics attributes such as gravity and mass.

The `SimulationServer` uses the host's local context to serve the cube's data. The example
sets `accept_control=True` to allow remote commands through the progression protocol's
control participant route. Otherwise, the commands fail with `NOT_SUPPORTED`. Anyone who can
reach the server can control the run, so set an access token unless you trust the network.

The server starts a `GrpcListener` from `isaacsim.transport.grpc` on a free loopback port.
It passes the listener's address to `controller.py` and waits for the run to end.
If the controller exits first, a watcher thread ends the run. An error exit fails the run.

## Controller

`controller.py` connects to the server through a `GrpcConnection` from `isaacsim.transport.grpc`.
It creates a `RemoteContext` with `stage_free=True`. Calls to its `simulation` property send
control commands to the server. The `drive` function edits the cube and controls the run.

- `step(100_000_000)` advances by 100 ms. `step_to(250_000_000)` advances to 250 ms.
  Both calls wait for the target time unless the run pauses or stops early. The controller
  checks the time before it reports the result.
- `run_until(350_000_000)` returns immediately. The controller polls `state` until the
  simulation pauses at 350 ms.
- `play()` runs as fast as possible. After `pause()`, the simulation continues until it
  can pause. Only then does `state` change to `PAUSED`.
- `stop()` ends the run permanently. `wait()` returns when the run ends.

The controller creates `Cube(context, "/Cube")` to resolve the path and check its type on the
server. The server must support the optional prim type hierarchy query for that check.

The controller reads the cube's world pose to report its height. It also edits the visibility
and display color that the scene defines. The following rules apply locally and remotely.

- Before the first start, you can read back changes to the cube's visibility and color
  immediately. A write to a new attribute can instead become input at time zero.
- If you pause after the first start and change the cube's visibility or color, an immediate
  read returns the previous value. The controller reads the new value after the next step.
  All writes in one request take effect together. Writing the same attribute on the same
  prim twice before that step returns `WRITE_CONFLICT`.
- Writing engine data after the first start sends a command to physics. For example, physics
  applies a velocity change before its next step. Read back the result after that step.

See the remote context guide for differences between local and remote writes. After the run ends,
the controller closes the remote context. This closes the joined simulation without issuing
a stop command to the server.

## Single process

`local.py` runs the simulation and controller together without a server. It loads PhysX,
creates and finalizes a local context for the scene, creates the simulation, and attaches
PhysX. It passes the local context and simulation to `drive` and prints the same `REPORT`
lines as the remote controller.

`local.py` closes the simulation first because it uses the context's stage.
Closing the simulation also closes PhysX.

Run both processes with `python main.py`, or the single process with `python local.py`.
