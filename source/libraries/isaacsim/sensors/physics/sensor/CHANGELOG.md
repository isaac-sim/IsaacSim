# Changelog

All notable changes to the `isaacsim.sensors.physics.sensor` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `make_physics_provider()` (C++ `makePhysicsProvider()`) supplies `Imu`, `JointState` and `Contact` by
  default. Register it with `PROVIDER_TOKEN` (`"physics"`) to match the default physics sensor products.
- `Imu` and `NoisyImu` use scene gravity unless you supply a value. They report orientation as a unit
  quaternion in (x, y, z, w) order. The sensor must align with the body origin and axes.
- `JointState` reports joint positions and velocities. Its `Efforts` output is invalid when projected joint
  forces are unavailable.
- `Contact` reports `ForceMagnitude` and `InContact` with configurable force thresholds and radius. Select
  `Contacts` to request individual contact positions, normals or impulses.
