# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `get_asset_root_path()` reads `ISAACSIM_ASSET_ROOT` on each call. An unset or blank value selects the public
  Isaac 6.3 asset collection. The function returns a path without checking availability. It takes no
  arguments; the 6.x keyword arguments, Kit settings and async variant are not supported.

### Deprecated

- The compatibility alias `get_assets_root_path()` emits `DeprecationWarning`. Use `get_asset_root_path()`.
