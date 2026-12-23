# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- C++ applications can create and query named poses with `CreateNamedPose`, `GetAllNamedPoses` and the
  `GetNamedPose*` helpers.
- C++ builds without Python install the schema resources under `share/isaacsim/schemas/isaacsim_robot_schema`.

### Changed

- Schema wheels now target OpenUSD 26.08 (`1usd2608`) with USD Exchange 3.1.0. The OpenUSD 25.05 and 25.11
  variants are no longer built.
- C++ helpers no longer require the robot schema plugin. `PopulateRobotSchemaFromArticulation` replaces
  relationship targets, respects sub-robot boundaries and applies `IsaacLinkAPI` only to rigid bodies.

### Removed

- Physics sensor schemas moved to `isaacsim-physics-sensor-schema`. Replace `omni.isaac.IsaacSensorSchema` and
  `isaacsim/robot/schema/sensor_tokens.hpp` with `isaacsim.sensors.physics.schema` and
  `isaacsim/sensors/physics/schema/Tokens.hpp`. The tokens moved to the `isaacsim::sensors::physics::schema`
  namespace with `g_k*` names; see the physics sensor schema changelog for the tokens with no replacement.
- The package no longer provides `omni.isaac.RangeSensorSchema`, RTX lidar and radar markers, the
  `IsaacBaseSensor` base class, or the deprecated range, lidar, generic and light-beam sensor types.

### Fixed

- Schema migration updates joint names and DOF order in the edit target without copying stronger opinions or
  changing referenced assets. It preserves unrelated API schema entries.
- `GetJointPose` composes the body1 frame correctly and handles joints excluded from the articulation.
- Robot traversal avoids duplicate links and sub-robot internals, recognizes legacy reference points and
  preserves non-rigid links during recalculation.
- Schema application skips instance proxies. Site detection excludes proxies, robot schema prims and named
  poses.

## [7.0.0a1] - 2026-09-16

### Added

- Robot USD schemas are generated, tested, and packaged through the standalone library CMake build.
- Pure Python wheel variants support the standalone USD 25.05 runtime and the extension USD 25.11 runtime.
- Schema tooling discovers rigid links and joints in disconnected components behind non-rigid frames.

### Changed

- Pure Python wheel variants require Python 3.12.
