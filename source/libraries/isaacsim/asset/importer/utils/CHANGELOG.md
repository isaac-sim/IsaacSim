# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Mesh decimation can simplify all meshes or only visual meshes within a specified error tolerance in
  millimeters.

### Changed

- PhysX schemas register from `physx-usd-schemas` when it is installed, with the bundled definitions as a
  fallback. Newton and MuJoCo schemas come from their provider packages. Joint conversion stores shared
  properties as Newton attributes and maps rotational D6 tuning to individual PhysX axes.
- Mesh operations use USD Optimize 1.4.0 with OpenUSD 26.08. Cleanup, normal and UV generation, and merging
  report an error if the optimizer is unavailable or fails.

### Fixed

- MuJoCo and PhysX drive conversion preserves angular gains, zero-damping position drives and force limits
  across round trips. It accounts for transmission gears and combines compatible position and velocity servos
  regardless of actuator order.
- MJCF-to-D6 conversion preserves signed joint limits and drive targets and locks unused axes.
- PhysX drive targets no longer overwrite the MuJoCo joint zero point (`mjc:ref`).

## [7.0.0a1] - 2026-09-16

### Added

- The independently built `isaacsim-asset` wheel includes `isaacsim.asset.importer.utils`.
- `stage_utils` provides explicit-stage helpers for querying and authoring time-code ranges.
- The asset importer provides PhysX-to-MuJoCo and PhysX-to-Newton conversion helpers.
- Standalone URDF conversion supports Newton and MuJoCo schemas.

### Changed

- The `isaacsim-asset` distribution is a platform-independent pure-Python wheel.
