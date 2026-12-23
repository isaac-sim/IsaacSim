# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Changed

- Schema wheels now target OpenUSD 26.08 (`1usd2608`) with USD Exchange 3.1.0. The OpenUSD 25.05 and 25.11
  variants are no longer built.

### Removed

- `isaacsim.robot_motion.schema.ext_path` and the search for Kit extension directories have been removed. The
  package registers the plugin from its own `robot_motion_schema` directory.

## [7.0.0a1] - 2026-09-16

### Added

- The robot motion USD schema is generated, tested, and packaged through the standalone library CMake build.
- Pure Python wheel variants support the standalone USD 25.05 runtime and the extension USD 25.11 runtime.

### Changed

- Pure Python wheel variants require Python 3.12.
