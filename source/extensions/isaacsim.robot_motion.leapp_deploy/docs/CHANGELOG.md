# Changelog

## [0.1.4] - 2026-12-08

### Changed

- Log warnings with `carb.log_warn` and drop the `isaacsim.common` dependency. Warning records now name the calling module as their source instead of the `isaacsim.robot_motion.leapp_deploy` channel, and `/log/channels` overrides for that channel no longer apply.

## [0.1.3] - 2026-11-30

### Fixed

- Correct LEAPP console severity, deduplicate CPU fallback warnings, and suppress harmless PyTorch diagnostics.

## [0.1.2] - 2026-11-24

### Changed

- Package the LEAPP controller implementation from this extension.

## [0.1.1] - 2026-11-23

### Added

- Dependencies added for aarch.

## [0.1.0] - 2026-11-12

### Added

- Deploy exported LEAPP policies through LeappController using RobotState inputs and outputs.
- Create a minimal RobotSpec from an exported policy's YAML description.
