# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Changelog

## [Unreleased]

### Changed

- On Windows, the desktop launcher also requests shutdown over its private IPC channel so that
  Electron can hide the window when standard input is unavailable.
- The disabled renderer selector shows a busy cursor only while the viewport switches settings.

## [7.0.0a2] - 2026-12-21

### Added

- Build browser and Electron clients with `@isaacsim/application`. Start a desktop client with
  `python -m isaacsim.application.client <manifest>`. Use a client and host from the same build.
- Combine stage, property and custom panels in saved layouts. Select multiple prims, edit their properties
  and move them together during playback or while paused. Read-only hosts disable editing.
- Use playback controls to play, pause, step or stop the simulation. `WorldStateClient` reads data
  at the latest published time or a specified time and sends untimed writes without retrying them.
- Managed viewports support picking, camera navigation, renderer selection and display through HTTP images,
  local GPU textures or WebRTC.
