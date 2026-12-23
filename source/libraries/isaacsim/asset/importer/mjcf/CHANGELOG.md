# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `MJCFImporterConfig` supports visual mesh decimation with a tolerance in millimeters.

### Changed

- `MJCFImporter` ships in the `isaacsim-asset` wheel instead of a Kit extension; the
  `isaacsim.asset.importer.mjcf` import path is unchanged. The Kit extension remains on 6.x.
- Imports produce OpenPBR materials and preserve Newton joint properties.

### Removed

- The deprecated `_mjcf` compatibility wrapper. Use `MJCFImporter` and `MJCFImporterConfig`.
- The ignored `MJCFImporterConfig.joint_drive_type` and `joint_target_type` fields. Configure actuator gains
  through the `override_*` fields.

### Fixed

- Drive conversion accounts for transmission gears, angular units and force limits, keeps zero-damping position
  servos and combines compatible position and velocity servos. It warns when it cannot represent a configuration
  without changing existing drives.
