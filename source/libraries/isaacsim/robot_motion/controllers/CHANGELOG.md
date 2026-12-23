# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Changed

- Ackermann, differential-drive and holonomic controllers require a shared `RobotSpec`: pass `robot_spec=` in
  place of `robot_joint_space=`. Pass states and timestamps to `forward()` by keyword.
- The holonomic controller takes `wheel_orientations` and `command_site_quaternion` as `xyzw` quaternions in place
  of `wxyz`, with identity `[0, 0, 0, 1]`. Reorder existing quaternions.

## [7.0.0a1] - 2026-09-16

### Added

- `isaacsim.robot_motion.controllers` provides Kit-independent Ackermann, differential-drive, and holonomic
  controllers and requires generated Python bindings at import time.

### Changed

- The `isaacsim-robot-motion` distribution requires `warp-lang>=1.16.0` and builds with
  `scikit-build-core>=1.0.3`.
