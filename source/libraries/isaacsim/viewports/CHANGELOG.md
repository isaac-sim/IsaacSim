# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Import `Viewport`, `CameraNavigation`, `RenderProductSource`, `SensorOutputSource`, `CallbackSource`,
  `DemandCallback`, `RenderVarDescription` and `ViewportFrame` directly from `isaacsim.viewports`.

### Removed

- The SDL debug window and `isaacsim.ovgl_viewport.debug` API are no longer available. Pass a `Viewport` to
  `isaacsim.viewer.Viewer` to display it in Electron or a browser.
