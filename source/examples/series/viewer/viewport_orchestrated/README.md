<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Orchestrated Electron viewport

Display the same cube as `viewer.viewport_direct`, with viewer control and rendering attached to a
simulation as participants. The viewer delivers images independently of the simulation steps.
`main.py` shows every participant attachment. The viewer does not own the simulation.

The `Viewport` owns the `CameraNavigation` configuration and the navigation state, with the same
eye and target as the direct example. The `Viewer` supplies the window and routes input. Closing the
viewer or the viewport does not delete or reset the camera prim.

The OVRTX backend requires an NVIDIA GPU with an RTX driver, even in headless mode.
The example test suite runs both OpenGL and OVRTX. To test only OpenGL, select
`viewer.viewport_orchestrated:lite_gl`. On Linux with Mesa installed, you can run that test with
`ISAACSIM_LITE_GL_FORCE_SOFTWARE=1` and `CUDA_VISIBLE_DEVICES=""` to exercise software rendering.
This does not test GPU detection on a machine without a GPU.

## Follow the frame

The application authors the scene through a `LocalContext` and finalizes it. Then it creates a
simulation over that stage and attaches two participants at distinct positions:

| Position | Participant | Work |
| --- | --- | --- |
| 1 | `viewer.control` | Apply queued camera input. |
| 2 | `renderer` | Render the scene, including the camera changes from position 1. |

`RationalRate(60)` sets the rate of both participants through their configurations. The attachment
position sets their order. The first step is 1 ns long, so it runs the activations at time zero.
After that, `FrameClock` supplies exact step intervals. Interactive runs enable its real-time pacing,
which waits only for the time remaining after the previous frame's work. Headless runs do not wait.
Pacing does not change simulation time.

The application never calls the attached participants. It keeps stepping, even when the scene does
not change, so that the viewer processes input. The viewport reads published pixels and optional
native GPU images from the simulation. Electron runs configure OpenGL for GPU textures only, and
headless runs configure it for CPU pixels only. OVRTX publishes CPU pixels. Reading a frame does not
change these settings.

Close the viewer and the viewport before the simulation, so that retained output is released before
the renderer shuts down. When the viewer closes, it waits for running control and delivery work;
later control activations do nothing. The scene context closes last, after all of its consumers.

## Options and expected output

The default opens Electron with OpenGL until you close its window. For OVRTX, use `--backend full.rtx`.
Both renderers use the same scene, camera and resolution. The example imports the backend before it
creates the stage, so that the renderer schemas are registered. OVRTX startup can take several
minutes on first use.

`--frames` limits the number of steps; headless runs default to 300. `--headless --frames 3` runs
without opening Electron. The tests compare the renderer’s configured library
with the library for the requested backend.
Before each step and at exit, they read the newest published image
and make sure that frames advance and show the cube. Successful completion prints
`Rendered lite.gl through the orchestrated viewport` (or `full.rtx`).
