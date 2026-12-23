<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Direct Electron viewport

Display a cube with explicit `viewer.control()` and `renderer.render()` calls. The example authors
the scene through the client APIs, finalizes its simulation context, and then creates an OpenGL
`StageRenderer`. It creates no orchestrated simulation and no participant. The viewer delivers
images independently of the loop.

The `Viewport` owns the `CameraNavigation` configuration and the navigation state. The `Viewer`
supplies the window and routes input to the viewport. The first `control()` call moves the camera
to the configured eye and target, which are the same as in `viewer.viewport_orchestrated`. Closing
the viewer or the viewport does not delete or reset the camera prim.

## Follow the frame

1. `control()` applies navigation input and refreshes pane visibility.
2. `should_render()` returns true when navigation or a newly visible pane needs a new image of the
   static scene.
3. `render()` publishes that image for the viewer to deliver.

The viewport borrows the context and reads the frames that the renderer publishes into it. The
renderer always enables GPU textures. Only headless runs enable CPU pixels, which the test reads.
To show the viewer in a browser or to record it, enable CPU readback. Reading a frame does not
change the renderer output. Context managers close the viewer, viewport, renderer and scene in that
order.

## Options and expected output

The default keeps Electron open until you close its window, with `control()` paced to 60 calls per
second. To look around, drag with the right mouse button. To fly, hold the right mouse button and
use WASD.

`--frames` limits loop iterations. Electron opens asynchronously, so a short run can end before
the window displays the first image. Omit `--frames` to inspect the cube interactively.

`--headless` runs without a window and renders on every iteration, even without a client.
It defaults to 300 iterations. Use `--headless --frames 3` to render three frames.

Successful completion prints `Rendered lite.gl through the direct viewport`. The test makes sure that
publications advance, that each image shows the cube, and that reading an image does not trigger
another render.

Compare this loop with `viewer.viewport_orchestrated`, which displays the same scene with scheduled
participants.
