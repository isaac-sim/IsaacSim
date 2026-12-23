<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Viewer

Compare two ways to display the same cube through the Electron viewer, then show it through two
renderers at once, and beside images that the application draws itself. Each example authors a 320
by 240 render product through the client APIs and starts with the same camera pose; the multiple
viewport example adds a second camera and product.

| Example | Who runs each phase | Renderer |
| --- | --- | --- |
| `viewer.viewport_direct` | The application calls viewer control and rendering. | OpenGL `StageRenderer` |
| `viewer.viewport_orchestrated` | The simulation schedules viewer control and rendering. | OpenGL or OVRTX |
| `viewer.viewport_multiple` | The simulation schedules viewer control and two renderers, one per camera. | OpenGL and OVRTX |
| `viewer.viewport_callback` | The simulation schedules viewer control and rendering; the application draws a second image. | OpenGL and a callback |

Start with the direct example. Then compare its loop with the participant attachments in the
orchestrated example. The multiple viewport example extends the orchestrated one to two cameras, one
rendered by OpenGL and one by OVRTX, side by side in one viewer. The callback example shows images
that do not come from the simulation, such as those of a renderer the application runs itself, beside
the scene. Scene creation, resource ownership and scheduling stay visible in each `main.py`.

In all four examples, the viewer delivers completed images independently of control and rendering.
A viewport over a RenderProduct reads pixels and optional native GPU images from the context, so it
does not need the renderer object. Direct OpenGL renders on demand. Scheduled renderers activate at
their configured rate. To render OVRTX on demand too, use the `StageRenderer` of
`isaacsim.rendering.manager`, which renders with any renderer library.
