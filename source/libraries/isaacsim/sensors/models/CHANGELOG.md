# Changelog

All notable changes to the `isaacsim.sensors.models` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `ImuModel` computes specific force, angular velocity, orientation and coordinate acceleration. C++ also
  provides `NoisyImuModel` for Gaussian noise and `ImuFilter` for rolling averages.
- `ContactModel` applies force thresholds and can restrict contact records to a radius around the sensor.
- `JointStateSample` holds joint positions, velocities and optional efforts. Python callers can validate Warp
  arrays with `is_usable()`.
