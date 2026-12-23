# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- On Linux x86_64, `PinkRobot` and `PinkIKController` support robot loading and differential inverse kinematics
  with a shared `RobotSpec`. The package includes Franka and UR10 configurations.
- Controllers can drive a subset of joints and use measured positions for the remaining joints.
  The solver holds the velocity of each uncommanded joint at zero. Unknown controlled joint names are rejected.
  Measured positions that overshoot a joint limit by up to `joint_limit_tolerance` are clipped to the limit.
- Pose conversion helpers support `xyzw` quaternions. Partial target updates preserve unspecified components.
