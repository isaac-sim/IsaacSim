# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `IsaacJointStateSensor` reports joint state for its parent articulation.
- The API schemas `IsaacPhysicsSensorAPI`, `IsaacContactSensorAPI`, `IsaacImuSensorAPI`,
  `IsaacJointStateSensorAPI` and `IsaacRaycastSensorAPI`. Each model API applies only to its matching type
  and composes `IsaacPhysicsSensorAPI` and `OmniSensorAPI`. Sensor models select prims by these APIs.

### Changed

- Contact, IMU and raycast schemas moved from the robot schema package to `isaacsim-physics-sensor-schema`. They
  keep their USD type names and now derive from `OmniSensor` instead of `IsaacBaseSensor`. Their measurement
  attributes, such as `threshold`, `radius`, the IMU filter widths and the ray attributes, are defined by the
  matching model API. Import `isaacsim.sensors.physics.schema` to register them.
- The C++ tokens moved from `isaacsim::robot::schema::sensors` in `isaacsim/robot/schema/sensor_tokens.hpp` to
  `isaacsim::sensors::physics::schema` in `isaacsim/sensors/physics/schema/Tokens.hpp`, and are named `g_k*`
  instead of `k*` (for example `kIsaacContactSensorType` -> `g_kIsaacContactSensorType`). Only type and API
  tokens remain. Attribute tokens such as `kThresholdAttr`, and the lidar, radar, light-beam and generic sensor
  tokens, have no replacement.

### Removed

- The `sensorPeriod` and `enabled` attributes are no longer defined. Existing assets still load, but the
  attributes are ignored. Use `omni:sensor:frameRate` for sampling frequency and `isaac:sensor:enabled` on the
  RenderProduct for capture.
