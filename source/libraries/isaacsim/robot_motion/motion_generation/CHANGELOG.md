# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `RobotSpec` defines the joints, named sites and typed signals that states, controllers and trajectories share.
  `SignalKey` names a typed signal, and `check_robot_state_specs()` checks that states match a `RobotSpec`.
- `SpatialState` supports forces, moments and force application points. Its validity array now has shape `(N, 7)`.

### Changed

- Import `isaacsim.robot_motion.motion_generation` in place of `isaacsim.robot_motion.experimental.motion_generation`.
  The package no longer requires Kit `isaacsim.core.experimental`. APIs that read the stage, such as
  `compute_obb()`, `compute_world_aabb()` and `WorldBinding`, take a `UsdContext` as their new first argument.
  States and obstacles use `xyzw` quaternions in place of the mixed `wxyz` inputs.
- Use named sites in place of `RootState`, `RobotState.root` and `RobotState.links`.
  Subclasses of `BaseController` and `Trajectory` must implement `robot_spec`.
  Pass controller states and timestamps by keyword.
- `TrajectoryFollower` requires a scalar boolean completion signal. After the final sample, it emits only
  that signal until you set another trajectory.
- Sparse reads of `JointState` values on CUDA stay on the source device and run on the current Warp stream.

### Fixed

- Oriented bounding boxes preserve the orientation of the USD bound.

## [7.0.0a1] - 2026-09-16

### Added

- `isaacsim.robot_motion.experimental.motion_generation` provides Kit-independent trajectory following, obstacle
  handling, and controller interfaces through the bundled OpenUSD runtime. The module requires generated Python
  bindings at import time.

### Changed

- The `isaacsim-robot-motion` distribution requires `warp-lang>=1.16.0` and builds with
  `scikit-build-core>=1.0.3`.
