# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Changelog

## [Unreleased]

### Fixed

- Opening a viewport while the first simulation step is running now returns a pending pane immediately.
  The pane can wait up to ten minutes for startup or reset, including recovery from a failed first step.
  Its 30-second creation timeout starts once the world is ready. If a pane closes during the first
  step of a reset, cleanup starts after the first successful step or on the next reset. The host
  retires the old camera and render product before a new pane reuses their paths.

## [7.0.0a2] - 2026-12-21

### Added

- `ApplicationHost` serves HTTP sessions on the local machine. `AppHost` also runs simulations and switches scenes.
- `World.open()` runs a scene in a local context. Attach viewport, inspection and editing services as needed.
  Viewports support picking, renderer changes, HTTP images, local GPU textures and WebRTC.
- HTTP clients can discover simulations, control playback and read or write World State. A host that runs
  the simulation acknowledges writes after publication.
