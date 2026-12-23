# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Changed

- `RmpFlowController`, `TrajectoryGenerator` and `CumotionTrajectory` take `robot_spec=` (a shared `RobotSpec`)
  in place of `robot_joint_space=`. Pass states and timestamps to `RmpFlowController.forward()` by keyword.
- World poses and pose conversion helpers use `xyzw` quaternions in place of `wxyz`. Reorder existing
  quaternions.

## [7.0.0a1] - 2026-09-16

### Added

- The shared `isaacsim-robot-motion` wheel includes `isaacsim.robot_motion.cumotion`, the cuMotion runtime, and Franka
  and UR10 configurations. The Python module requires generated bindings at import time.

### Changed

- The distribution requires `warp-lang>=1.16.0` and builds with `scikit-build-core>=1.0.3`.
