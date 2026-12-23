<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Render a cube

This step adds rendering to **Simulate a Cube**. It creates the same scene, simulates it with
OvPhysX, and renders sampled frames of a camera sensor with the sensor participant of
`isaacsim.sensors.participant`.

The physics engine and the camera's renderer share one OVStage. A single `LocalContext` authors the
scene through OpenUSD. It moves the scene to OVStage with `finalize()`.

`CameraSensor` in `isaacsim.client.prims.sensors.rendered` creates the camera, required sensor schemas,
render product, and `LdrColor` variable. The render product names the provider that renders it:
`full.rtx`, the RTX renderer's ID, by default. The camera samples at the physics rate. The example uses its camera and
render-product accessors to configure the lens, pose, and resolution.

A `Simulation` steps a `PhysicsParticipant` at 60 Hz. Each physics step publishes the cube's pose
to the stage as a new OVStage version. These participants then run at the same time, in order:

1. **Control** reads the cube's height. At each sampled step it publishes a frame request.
2. **Camera**, a sensor participant with a rendered provider (`make_render_provider`), reacts to the request. It renders the
   pose of the step that just completed through a renderer of its own, and publishes the image as
   the camera's `LdrColor` sensor output.
3. **Save** reacts to the camera, reads the frame with `read_output_frames`, checks its time, and
   writes the PNG.

Only the control's requests trigger the camera, so it publishes a frame only at the sampled steps.

## Options

By default, the example writes frames to a new temporary directory. To select a directory, use
`--output PATH`.

The example saves every fifteenth physics step and the final frame. The sensor participant publishes
no frame at time zero, where no simulation time has elapsed: it keeps the newest frame of each step,
and time zero has no step. So the example saves no initial frame (`frame_0000.png`), and the first
saved frame is step 15. It stops when
the cube's height changes by less than 0.001 units for three steps, or after 300 steps. It prints
the cube's travel, the number of saved frames, and the output directory.

`test.py` runs the example in a temporary directory. It checks that the cube falls and settles on the
ground, that the expected frames were saved, and that the saved images contain scene detail and change
during the fall. Run it through the example test runner.

## Requirements

The repository pins `ovrtx` and `ovsensors` in its `pixi.toml` runtime environments. You must have
a GPU with an operational RTX driver.
