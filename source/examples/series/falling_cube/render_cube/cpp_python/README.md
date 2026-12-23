<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Render a cube with C++ and Python

This is the C++ version of **Render a Cube**. The code in `Bindings.cpp` creates the scene from
**Simulate a Cube**. It simulates the scene with OvPhysX and renders sampled frames of a camera
sensor with the sensor participant of `isaacsim.sensors.participant`. It uses only public Isaac Sim
C++ APIs.

The physics engine and the camera's renderer share one OVStage. A single `LocalContext` authors the
scene through OpenUSD. It moves the scene to OVStage with `finalize()`.

`CameraSensor` in `isaacsim::client::prims::sensors::rendered` creates the camera, required sensor schemas,
render product, and `LdrColor` variable. The render product names the provider that renders it:
`full.rtx`, the RTX renderer's ID, by default. The camera samples at the physics rate. The example uses its camera and
render-product accessors to configure the lens, pose, and resolution.

`isaacsim::sensors::rendered::makeRenderProvider` creates a provider that renders with the OVRTX
library. `isaacsim::sensors::participant::SensorParticipant::create` creates the camera: a sensor
participant that finds the render product at `/Render/Product` on the stage and runs that provider for it.

A `Simulation` steps a `PhysicsParticipant` at 60 Hz. Each physics step publishes the cube's pose
to the stage as a new OVStage version. These participants then run at the same time, in order:

1. **Control** reads the cube's height through `RigidBody`. At each sampled step it publishes a
   frame request.
2. **Camera**, the sensor participant, reacts to the request. It renders the pose of the step that
   just completed through a renderer of its own, and publishes the image as the camera's `LdrColor`
   sensor output.
3. **Save** reacts to the camera, reads the frame with
   `isaacsim::sensors::outputs::readOutputFrames`, checks its time, and writes the PPM file.

Control and Save implement `IViewParticipant`, so the simulation runs them on its own workers. Only
the control's requests trigger the camera, so it publishes a frame only at the sampled steps. The
calling thread advances the simulation one physics step at a time until the control finishes.

`Workflow` owns the resources. It closes the simulation, which closes the participants: the camera
releases its renderer, and physics detaches the engine. Then it closes the stage.

## Why a Python entry point

The example builds as a Python extension and starts through `main.py`. The entry point preloads the
Client and simulation-context packages. On Windows, it registers native runtime directories. It
imports the OvPhysX engine package before it loads the extension. It imports
`isaacsim.sensors.rendered`, which loads the ovsensors runtime that the extension links, and resolves
the OVRTX library path with `renderer_library(RtxConfig())`. It also selects the output
directory. Scene authoring, physics stepping, rendering, and image writing run in C++.

## Options

By default, the example writes frames to a new temporary directory. To select a directory, use
`--output PATH`.

The example saves every fifteenth physics step and the final frame. The sensor participant publishes
no frame at time zero, where no simulation time has elapsed. So the example saves no initial frame
(`frame_0000.ppm`), and the first saved frame is step 15. It stops when the cube's height changes by
less than 0.001 units for three steps, or after 300 steps. It prints the cube's travel, the number of
saved frames, and the output directory.

`test.py` runs the example in a temporary directory. It checks that the cube falls and settles on the
ground, that the expected frames were saved, and that the saved images contain scene detail and change
during the fall. Run it through the example test runner.

## Requirements

The repository pins `ovrtx` and `ovsensors` in its `pixi.toml` runtime environments. The `ovsensors`
package supplies the CMake package and runtime that the sensors libraries link against. The `ovrtx`
package supplies the renderer library. You must have a GPU with an operational RTX driver.
