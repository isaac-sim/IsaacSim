<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Open a USD file in Electron

Open a USD scene in the shared Electron viewer. Pass a local USD file, a `file://` URL, or a URL
that OpenUSD's resolver opens as the positional argument; the example reports a URL that OpenUSD
cannot open. With no argument, the example opens the included `scene.usda`, a static cube and
light.

The example creates an in-memory stage that uses the file as a sublayer, and adds its camera and
render product to that stage. Stage metadata does not compose through sublayers, so the stage takes
the file's own metadata from `make_scene_root_layer()` of `isaacsim.context.usd`. The original file
stays unchanged, and relative references and textures resolve against their original layers. The
camera starts framed around the scene geometry. A simulation schedules viewer control and OpenGL
rendering at 60 Hz, with no physics participant. The viewer delivers completed images
independently. The loop advances the simulation until the viewer closes or the run reaches its
frame or time limit.

The file must follow the simulation stage convention of the libraries: Z-up, in meters and
kilograms. When the example finalizes the stage, it refuses another file with a `StatusError`
(`INVALID_ARGUMENT`) that names the metadata to author.

## Prerequisites

Installing `isaacsim-viewer` also installs `isaacsim-application-runtime`, which supplies
Electron. Source library builds include the Electron payload.

## Controls

To look, drag with the right mouse button. To fly, hold the right button and use WASD/QE. To orbit,
Alt-drag. To dolly, scroll. To finish, close the window.

The left control strip is hidden by default. Python applications can show it with
`Viewer(viewport, ViewerConfig(panels=["viewports", "toolbar"]))`.

## Options

- `--browser` serves the same UI without Electron and prints a URL to open. Treat this URL as a
  local access credential.
- `--headless` renders without a window or browser.
- `--frames` and `--seconds` limit the run for automated checks. Zero, the default, means
  unlimited. Outside headless runs, `--frames` counts only steps taken while a client shows the
  viewport.

## Expected output

The example prints `USD scene ready.` when the viewer starts. At exit, if it counted any frames, it
prints their number, such as `Rendered 3 frame(s).` for `--headless --frames 3`.
