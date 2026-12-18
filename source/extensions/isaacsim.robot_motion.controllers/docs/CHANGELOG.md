# Changelog

## [2.0.4] - 2026-12-08

### Changed

- Log warnings with `carb.log_warn` and drop the `isaacsim.common` dependency. Warning records now name the calling module as their source instead of the `isaacsim.robot_motion.controllers` channel, and `/log/channels` overrides for that channel no longer apply.

## [2.0.3] - 2026-12-03
### Changed
- Update controller gravity checks for Newton 1.9 local/global world storage.

## [2.0.2] - 2026-11-24

### Changed

- Package the controller implementation from this extension and run its API and tuning tests through Kit.

## [2.0.1] - 2026-11-19

### Fixed

- Accept non-contiguous live signal views in `DifferentialIKController`, `JointImpedanceController`, and `OperationalSpaceController`, including updated values during CPU/CUDA graph replay.

## [2.0.0] - 2026-11-18

### Added

- `OperationalSpaceController` with hybrid pose/wrench control, sensor-frame feedback, null-space posture control, USD factories, and CPU/CUDA graph capture.
- Constant-or-`SignalKey` stiffness and damping for `JointImpedanceController` and its USD factories.

### Changed

- Expose explicit, typed `DifferentialIKController` and `OperationalSpaceController` options in both USD factories for autocomplete.
- Accept constants or caller-created `SignalKey` arguments for Differential IK gains and operational-space gains and frames.
- Replace Differential IK's `None`-selected live gains and per-step gain keyword arguments with declared signals: pass a `SignalKey` to the constructor, declare it in `RobotSpec.signals`, and supply its value in every setpoint state. `None` remains valid only where an optional input is unused.
- Retain unused `forward()` and `reset()` keyword arguments for `BaseController` compatibility; they do not set live inputs.

### Fixed

- Snapshot constant operational-frame arrays so caller mutations cannot separate motion and wrench frames.

## [1.4.0] - 2026-11-16

### Added

- Public bounded gain comparisons with shared controller adapters, raw samples, readback checks, and reproducible metrics.

## [1.3.0] - 2026-11-12

### Added

- `DifferentialIKController` with joint position and velocity targets, configurable solver methods, joint-limit avoidance, and null-space posture control.

## [1.2.0] - 2026-11-12

### Added

- `JointImpedanceController` with configurable controlled joints, stiffness and damping gains, gravity and Coriolis compensation, inertia decoupling, and CUDA graph capture of the dynamics step.

## [1.1.2] - 2026-11-10
### Changed
- Stage Python sources directly without invoking the standalone library wheel build.

## [1.1.1] - 2026-11-09

### Changed

- Resolve the published common runtime through the `isaacsim.common` extension.

## [1.1.0] - 2026-10-15

### Changed

- Accept absent estimated states in controller signatures; reject missing required feedback through the existing failure contract.

## [1.0.0] - 2026-10-14

### Changed

- Read Ackermann direct commands from typed setpoint signals instead of runtime kwargs.

## [0.4.0] - 2026-08-27
### Changed
- Deliver the controller implementation by staging selected packages from the `isaacsim-robot-motion` wheel in the Kit extension while retaining the existing tests and public import path.

## [0.3.2] - 2026-08-26
### Changed
- Routed controller warnings through `isaacsim.common.logging` to remove the direct Carbonite dependency.

## [0.3.1] - 2026-07-29
### Changed
- Corrected `HolonomicController` test wording: mecanum wheel geometry is read from prim attributes, not an applied API schema.

## [0.3.0] - 2026-07-27
### Added
- `HolonomicController`: single-robot holonomic (omni / mecanum) drive controller wrapping `ControllerHolonomicDrive`, with site-setpoint command, configurable wheel geometry, mecanum roller angles, speed clamping, and CUDA graph capture.

## [0.2.0] - 2026-07-24
### Added
- `AckermannController`: single-robot Ackermann steering controller wrapping `ControllerAckermann`, with site-setpoint and direct-command modes, configurable forward/rotation axes, per-axle radii and track widths, speed and angle clamping, CUDA graph capture, and stateful theta hold near zero speed.

## [0.1.0] - 2026-07-22
### Added
- `DifferentialDriveController`: single-robot differential drive controller wrapping `ControllerDifferentialDrive`, with configurable forward/rotation axes, speed clamping, and CUDA graph capture.
