# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim-sensors-schema` provides the sensor publication schema through `isaacsim.sensors.schema`. On a
  RenderProduct, use `isaac:sensor:enabled` to control capture, `isaac:sensor:host` to select the host (default
  `0`) and `isaac:sensor:provider` to select the provider. `ENABLED_ATTRIBUTE`, `HOST_ATTRIBUTE` and
  `PROVIDER_ATTRIBUTE` name these attributes.
