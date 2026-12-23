<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# View physics that runs in another process

Show a falling cube in the Electron viewer while PhysX simulates it in a second process. This is the
two-process version of the falling-cube viewer example (`falling_cube.visualize_simulation`).

| Process | File | Participants | Work |
| --- | --- | --- | --- |
| Viewer | `main.py` | Viewer control, OpenGL renderer | Own the stage and the run, render the cube, and show it. |
| Physics | `physics.py` | PhysX | Simulate the cube on its own copy of the scene and send its pose to the viewer's process. |

`scene.py` holds what both processes share: the simulation's identifier, its rate and the scene.

## Viewer process

The viewer's process authors the scene and the viewport, and attaches viewer control, physics and
the renderer in that order. Physics is attached as a participant that runs elsewhere, with
`initialization=True`, so its initial state is published before time zero. A `SimulationServer`
serves it through a `GrpcListener` from `isaacsim.transport.grpc` on a free loopback port. Started with
the viewer's context, it answers the reads of contexts that join the run from that context. Its
`bind_participant` binds physics at 60 Hz. The process then starts `physics.py` with the address
the listener bound and steps the run. The renderer draws whatever pose physics published, as it would in one process.
With a desktop, physics stays suspended until the viewer shows its first image, and the landed cube
stays navigable until the window closes. The cube's height is read through the viewer's context,
from the pose physics published, since this process has no physics engine.

## Physics process

`physics.py` uses a `GrpcConnection` from `isaacsim.transport.grpc` to create a
`RemoteContext` from `isaacsim.context.remote`. It joins the viewer's simulation and
authors the same scene so that prim paths and initial values match. After `finalize()`,
the physics process has its own copy of the stage.

The physics process attaches PhysX to `context.simulation` and waits for the run to end.
The participant's position must match the viewer's binding. PhysX updates its copy of the
stage and sends the transforms to the viewer after each step.

## Options

- `--headless` renders CPU images without opening Electron, and finishes once the cube has landed.
  On Linux, this mode can use Mesa software rendering without a GPU. Install `libegl-mesa0` on
  Ubuntu. On Windows, OpenGL requires a GPU with an OpenGL 4.1 driver even in headless mode.

On Linux without an NVIDIA GPU, the test runner skips this example. To run it with Mesa, append
`-- --headless` to the run command.
