# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim.viewer.Viewer` displays one or more viewports in Electron or a browser. Install the `lite-gl`,
  `lite-vk` or `full-rtx` extra of `isaacsim-viewer` to include a renderer.
- `ViewerConfig` controls layout, camera navigation, clicks and HTTP image encoding. Enable the read-only
  stage and property panels for viewports with access to simulation data.
- Run `control` directly or schedule it with the simulation. With scheduled control, `wait_until_ready()`
  steps the simulation until a client draws its first frame. You can suspend physics while waiting.
- Use `should_render()` to check demand and `read_frame()` to retrieve a viewport's latest frame.
- The viewer borrows its viewports. Close the viewer and viewports before closing the simulation.
