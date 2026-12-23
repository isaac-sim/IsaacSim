# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `Viewport` displays frames from a render product, a camera sensor or an application callback. Closing the
  viewport closes its source and preserves the scene camera.
- `RenderProductSource` lets you switch RenderVars and preview depth, distance and normals in color without
  changing the raw frames. `SensorOutputSource` shows one `LdrColor` or `LdrColorSD` output.
- `CameraNavigation` supports direct and scheduled camera updates. With navigation enabled, `on_click`
  receives a world-space ray. It requires a perspective camera without aperture offsets and an uncropped product.
- `read_publication()` reports the producer generation and capture ordinal without reading pixels.
