# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Falling Cube shows how to save camera frames in Python and in C++ with Python bindings.
- Orchestration covers local simulation, event-triggered capture, viewing remote physics and running physics,
  rendering and control in separate processes.
- Electron Viewer demonstrates direct and scheduled rendering, side-by-side OpenGL and RTX viewports, and custom
  images supplied by a callback.
- Robot Asset Workflow imports URDF and MJCF robots, transforms USD assets, exports URDF and simulates an
  imported robot.
- Robot Policy runs an Isaac Lab locomotion policy on the H1 humanoid with CPU PhysX and Warp inference.
- Motion Generation adds Franka target tracking with Pink inverse kinematics.
- Synthetic Data Generation covers annotation capture, capture without simulation and while paused, multiple
  cameras, dataset and custom writers, episode recording and replay, and capture triggered by contact, proximity
  or IMU readings.

### Changed

- Falling Cube, Motion Generation and Physics Sensors author scenes through `isaacsim.client` over a
  `LocalContext` and step physics through a participant of a local `Simulation`.
- Motion Generation controllers and states share a `RobotSpec`. The differential-drive example accepts
  `--headless` and reports displacement along Y.

### Removed

- The Falling Cube (OV SIM API) and OVGL Viewport series have been retired. See Orchestration for distributed
  simulation and Electron Viewer for viewport examples.

## [7.0.0a1] - 2026-09-16

### Added

- The Falling Cube sequence demonstrates Foundation stage authoring, OvPhysX simulation, and OpenGL visualization.
- The Falling Cube OV SIM sequence compares in-process and gRPC clients for the same authoring and simulation workflow.
- The Motion Generation collection demonstrates mobile-base control, Cartesian target tracking, joint-trajectory
  following, and state-machine-driven pick and place.
- The Physics Sensors collection derives IMU and joint-state readings from simulated physics state.
- The OpenGL Viewport example combines Foundation stage authoring with the lightweight C++ debug viewport.
