# Changelog

## [0.2.6] - 2026-12-13

### Fixed

- Include third-party license notices in the Linux ARM64 extension archive.

## [0.2.5] - 2026-12-03
### Fixed
- Preserve fixed mounts between controlled joints so arm and gripper links share one root in the synthesized URDF.

## [0.2.4] - 2026-12-02
### Fixed
- Let idle PhysX articulations sleep and clear controller effort when the manager is removed during playback.

## [0.2.3] - 2026-11-13
### Fixed
- Keep per-prim URDF exports in private temporary directories with stable paths between exports.

## [0.2.2] - 2026-11-10
### Fixed
- Preserve the active physics scene while exporting the controller's robot description.

## [0.2.1] - 2026-10-28
### Fixed
- Export Jazzy ROS 2 Control robot descriptions as URDF 1.0 while retaining URDF 1.2 for Lyrical.

## [0.2.0] - 2026-10-09
### Added
- Add a ROS 2 Lyrical backend using the bundled Lyrical ros2_control packages.

### Removed
- Remove ROS 2 Humble backend support.

### Fixed
- Build the ROS 2 Lyrical control backend on Windows.

## [0.1.6] - 2026-09-01
### Fixed
- Use the Jazzy controller-manager trigger clock to prevent negative time deltas during controller switching.

## [0.1.5] - 2026-08-24
### Fixed
- Replace non-finite effort and velocity limits in synthesized URDFs so controller initialization succeeds.

## [0.1.4] - 2026-08-11
### Fixed
- Fill effort and velocity limits for continuous joints in synthesized URDF.

## [0.1.3] - 2026-07-21
### Added

- Run the ROS 2 Control smoke test from the extracted standalone package during native Python testing.

### Fixed

- Load each ROS 2 Control backend only from its distribution-specific `lib` directory, preventing duplicate plugin registration after archive extraction.
- Reject unsupported ROS 2 distributions with an explicit diagnostic instead of searching for a nonexistent C++ backend.

## [0.1.2] - 2026-07-20
### Changed
- Renamed C++ headers from `.h` to `.hpp`; update downstream include directives.

## [0.1.1] - 2026-06-30
### Fixed

- Propagate controller YAML parameters to dynamically loaded controllers on ROS 2 Humble.
- Stop the idle controller executor when no managers remain, avoiding a race with ROS shutdown.
- Avoid a teardown-side update that can deadlock controller switching.

## [0.1.0] - 2026-06-12
### Added

- In-process ros2_control `ControllerManager`, driven from the physics post-step callback.
- `IsaacSimSystem` `hardware_interface::SystemInterface` exposing joint position/velocity/effort command and state interfaces via the physics tensor API; engine-agnostic (PhysX and Newton).
- `Ros2ControlManager` Python API with a per-Play lifecycle; `isaacsim.ros2.nodes` provides the corresponding `ROS2ControlManager` OmniGraph node.
- Live URDF synthesis from the USD stage, latched `/robot_description`, and configurable `use_sim_time`.
- Multi-robot support via namespaced managers; a duplicate `targetPrim` is a hard error.
- IMU and force-torque sensor state interfaces that feed the upstream `imu_sensor_broadcaster` and `force_torque_sensor_broadcaster`.
- Engine-agnostic mimic joints.
- ROS 2 Humble and Jazzy.
