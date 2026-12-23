# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Python Warp functions transform points, poses, quaternions, Jacobians, spatial velocities and
  wrenches on CPU or CUDA. They support single inputs and batches.
- C++ `Rotation.hpp` provides quaternion arithmetic, vector rotation and quaternion averaging on
  CPU and CUDA arrays. The default component order is `xyzw`. Use `rotationFormat` to select `wxyz`.
