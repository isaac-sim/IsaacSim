<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Render and control a simulation from separate processes

This example drops a cube onto a ground plane with three processes. The host runs PhysX at 60 Hz.
A renderer process renders the cube at 30 Hz and saves the frames as PNGs. A controller
process runs the simulation for one simulated second and stops it. It runs without a window;
rendering needs an NVIDIA GPU.

| Process | Stage | Role |
| --- | --- | --- |
| Host, `main.py` | The authoritative stage | Authors the scene, runs PhysX at 60 Hz, and serves the run with a `SimulationServer`. It never plays the run itself. |
| Renderer, `renderer.py` | Its own stage, authored from the same `scene.py` | Joins the host's simulation with a `RemoteContext` and renders its camera sensor at 30 Hz. |
| Controller, `controller.py` | None | Runs the simulation for one second, then stops it. |

## Run

`python main.py` writes the frames to a new temporary directory and prints it; `--output DIR`
selects one. The default renderer is OpenGL; `--backend full.rtx` selects OVRTX. First-use shader
compilation can take several minutes.

## Host

The host authors the scene, attaches PhysX at position 1, and attaches the renderer's slot at
position 2 without a participant and with `initialization=True`: the renderer runs in another
process, and time zero waits for its initialization activation. The `SimulationServer` binds the
renderer at 30 Hz, accepts run commands (`accept_control=True`), answers the reads of the joined
processes from the host's context, and admits only requests with the access token the host
hands to the processes it starts. It listens through a `GrpcListener` from
`isaacsim.transport.grpc` on a free loopback port. The host starts both processes with the address
the listener bound and waits for the run to end. A process that exits with an error fails the run.

## Renderer

The renderer's process authors the same scene, so prim paths and initial values match the host's.
The camera is a sensor (`OmniSensorAPI`) that samples at 30 Hz, and its render product names the chosen
renderer's ID as its provider. The
process joins the host's simulation and attaches a sensor participant of
`isaacsim.sensors.participant`, with a rendered provider (`make_render_provider`) over the chosen renderer, at the position
the host gave its slot. The participant renders the camera with a renderer of its own, separate
from the renderer participant that serves viewports. When it initializes, it lists the physics
bodies of its stage, here the cube, and declares their transforms as its inputs. Before each frame
those values are read from the host at the frame's time into this process's stage, so each frame
shows the latest physics step at or before it. The ground, light and camera are static and keep
the scene's values. Bodies added on the host after the participant initialized are not read.
`make_remote_context(..., sync=[(paths, attribute)])` adds inputs, for example `visibility` in a
scene that animates it.

Each frame is the camera's `LdrColor` sensor output. Like any output of the participant, it reaches
the host's simulation, so this process reads it there with `read_output_frames` through its
`RemoteContext`, as any process that joins could, and saves each new one it finds as
`frame_<time in ns>.png`. During the run the context reads the state the host last published, and
once the run ended, its final state. Before the host publishes the first frame, the frame reads as
unpublished, and the read is repeated. It polls for frames, so when the run outpaces it, it skips
some.

## Controller

The controller makes a `RemoteContext` without a stage and runs the simulation for one second with
`step()` as soon as it starts: the host's time zero waits for the renderer to join and initialize,
so no other signal is needed. It then calls `stop()`, which ends the run normally: the renderer
sees it end and finishes, and so does the host.

## Test

`test.py` runs all three processes. It checks that the renderer saves at least two frames
on the 30 Hz schedule. The last frame must have a timestamp of one second and cannot be blank.
The test also checks that the cube falls in the host simulation and moves between the
first and last images.
