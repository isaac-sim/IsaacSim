<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# MicroDuck navigation demo

Use Newton to simulate a Pollen Robotics MicroDuck walking between goals. The navigator
plans a path around fixed obstacles on a grid. It sends velocity commands to the public
Isaac Lab flat-terrain policy, which controls the robot's gait. The navigator restarts
the robot if it stalls repeatedly or cannot recover from a fall.

The desktop viewer and the rendering test use OVRTX and require an NVIDIA GPU with an RTX
driver. A headless run skips rendering.

Click the floor in the viewport to set a goal. The navigation panel also sets goals from buttons
and restarts the robot. `--goals` selects the goals to visit in order. `--headless` runs the route
without the desktop viewer, then exits.
`--duration` stops after that many simulated seconds.
Without assets or physics, `test.py` checks navigator decisions and asset-root normalization. Scene checks
cover low collider footprints, nested-instance expansion, transforms, material bindings, and static props.
The test also requires a 0.5 m walk without falling and renders the scene to check that crates and floor remain visible.
Navigation approximates obstacles with horizontal bounds of low prop colliders, regardless of visibility.

OVStage resolves the referenced robot, props, and textures when the scene is populated.
A small OpenUSD composition override then disables instanceability on the referenced robot and props
before native configuration and physics attachment; the OVStage-to-Newton importer requires expanded colliders.
The scene uses the versioned SimReady props in the Isaac 6.3 asset collection. Set
`ISAACSIM_ASSET_ROOT` to an equivalent 6.3 asset mirror when needed. The ONNX model,
environment configuration, and observation descriptor ship with the demo under `robot_policy/bundled/`
and are read directly.

Launch the demo with `isaacsim-cli run demo.microduck.navigation`.

## Interpret startup messages

On Windows, `No OpenUSD plugin manifest found beside` the Python bindings means the native
loader did not find a manifest in its two local search paths. Python can still discover the
plugins through the OpenUSD package. If stage creation fails, check the OpenUSD installation.

When the asset root is remote, OpenUSD can report `Could not open asset` while composing the
stage. An `unchecked selection` means it could not verify a variant against that remote layer.
The runtime loads the referenced assets later. Check that the robot and props appear and that
the robot can navigate. If assets are missing or loading fails, check network access and
`ISAACSIM_ASSET_ROOT` before continuing.

The CLI hides OpenUSD environment override banners by default, including the long list of MDL
paths. Set `TF_ENV_SETTING_ALERTS_ENABLED=1` before launching the CLI to inspect those settings.
