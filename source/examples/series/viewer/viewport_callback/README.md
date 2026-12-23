<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Show application-drawn images in a viewport

Show the cube from `viewer.viewport_orchestrated` beside images that the application draws itself,
in one window. OpenGL renders the scene into a RenderProduct, and the first viewport reads it through a
`RenderProductSource`. The second viewport shows moving stripes that the example draws with NumPy
after each step and returns from a `CallbackSource`. The same pattern shows images from any producer
outside the simulation, such as a renderer that the application runs itself.

## Two kinds of source

| | `RenderProductSource(context, product)` | `CallbackSource(read, demand=...)` |
| --- | --- | --- |
| Frames come from | A renderer or sensor that publishes the product into the simulation | `read()`, which returns the newest `ViewportFrame` or None |
| Camera navigation and clicks | Yes, with `navigation=CameraNavigation(...)` | No; the viewer cannot move the camera that drew the image |
| Output menu | The product's RenderVars, such as color and depth | None |
| `source_id` | Defaults to the RenderVar shown first | Required |

`demand` tells the application whether a pane shows the viewport, and at what size, so it can draw
at the pane size. The viewer calls `read` and `demand` from its own threads, so the example's
`Canvas` guards its image and size with a lock. No render produces these images, so the canvas never
makes the viewer ask the simulation to render. Frame ids start at one, so code that calls
`read_publication` never mistakes the first image for the `(0, 0)` reported before it.

## Follow the frame

1. The simulation activates viewer control, which applies the scene camera's input.
2. The OpenGL participant renders the scene's product in the same step.
3. After the step, the example draws the next canvas image.
4. The viewer delivers each viewport's newest image independently of the step. For the canvas, it
   calls `read` when a pane needs a new image.

Each viewport owns its source and closes it when it closes. Context managers close the viewer, the
viewports, the simulation, the renderer and the scene in that order.

## Options and expected output

The default keeps Electron open until you close its window, stepping at 60 frames per second. To
limit the run, use `--frames`; headless runs default to 300 frames. Drag with the right mouse button
in the scene pane to look around; the canvas pane does not navigate. `--headless --frames 3` steps
three frames without opening a window.

Successful completion prints `Rendered a scene viewport and a callback viewport`. The test reads both
viewports through `viewer.read_frame(source_id=...)` before each step, and makes sure the scene shows
advancing frames with visible content and the canvas shows the newest image the example drew.
