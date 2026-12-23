<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Multiple Electron viewports

Show two views of the cube from `viewer.viewport_orchestrated` side by side in one window.
OpenGL renders one view and OVRTX renders the other.

The example creates two cameras with `CameraSensor.define`. Each camera has its own render
product. The provider token selects the renderer for each product. One uses the OpenGL
renderer's `RENDERER_ID` and the other uses the RTX default.

The simulation runs an OpenGL participant and an `isaacsim.rendering.manager` participant
configured with `RtxConfig`. Each renders only its own product. One `Viewer` displays both
products in separate `Viewport` instances.

Each viewport needs its own camera and RenderProduct, and each renderer renders only the products in
its configuration. The viewer shows the viewports in the order given, in panes `viewport:0` and
`viewport:1`, side by side unless `ViewerConfig.layout` arranges them. Both viewports read the same
context, as every `RenderProductSource` of one viewer must. Each has its own `source_id`, which
defaults to its RenderVar path. The `label` names each viewport in the client.

Both windowed and headless runs use OVRTX and require an NVIDIA GPU with an RTX driver.

## Follow the frame

1. The simulation activates viewer control first, which applies the camera input of both viewports.
2. The OpenGL and OVRTX participants then render their own products in the same step and publish them
   at their own ordinals.
3. The viewer delivers each viewport's completed image independently of the step.

The viewer owns the viewport manager that its window subscribes through. It registers both viewports
when it is created, and unregisters them when it closes. Context managers close the viewer, the
viewports, the simulation, the renderers and the scene in that order. To keep a camera at its
authored pose with no navigation, omit that viewport's `navigation` argument.

## Options and expected output

The default keeps Electron open until you close its window, stepping at 60 frames per second. To
limit the run, use `--frames`; headless runs default to 300 frames. Drag with the right mouse
button in either pane to look around that camera. `--headless --frames 3` steps three frames
without opening a window. OVRTX takes longer than OpenGL to start.

Successful completion prints `Rendered OpenGL and OVRTX viewports of one scene`. The test reads each
viewport's image through `viewer.read_frame(source_id=...)` before each step and makes sure that
both renderers publish advancing frames with visible content. Reading an image must not trigger
another render.
