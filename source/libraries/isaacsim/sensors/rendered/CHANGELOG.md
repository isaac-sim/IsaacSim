# Changelog

All notable changes to the `isaacsim.sensors.rendered` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `make_render_provider()` (C++ `makeRenderProvider()`) creates a sensor provider from a renderer library or
  configuration. Register it under the renderer's `RENDERER_ID`. `renderer_library(config)` returns the
  absolute path of the library that a renderer configuration names.
- OpenGL and Vulkan support cameras. RTX also supports lidar and radar. An unsupported output produces an
  invalid frame for that RenderVar.
- In a joined simulation, rendered sensors use physics body transforms from the host.
