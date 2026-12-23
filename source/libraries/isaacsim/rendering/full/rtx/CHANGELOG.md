# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Install `isaacsim-rendering[full-rtx]` or `isaacsim-rendering-full-rtx` and set
  `RendererConfig.provider_config` to `RtxConfig()` to use RTX for cameras, lidar, radar and path tracing.
- Use `RENDERER_ID` (`"full.rtx"`) to register the RTX provider with a sensor participant. Native applications
  can set `ISAACSIM_FULL_RTX_LIBRARY` to choose the OVRTX library to load.
