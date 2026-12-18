# Changelog

## [0.3.2] - 2026-12-10
### Fixed
- Use final Newton actuator controls, bias attributes, and effort-speed clamping while preserving Isaac Sim configuration fields.

## [0.3.1] - 2026-12-03
### Changed
- Update real-model actuator fixtures for Newton 1.9's target-index validation.

### Fixed
- Use Newton 1.9 command-interface delays without deprecation warnings.
- Preserve configured delay capacity in USD-built actuator groups.

## [0.3.0] - 2026-12-01
### Fixed
- `add_actuator`: require exactly one target joint to prevent target loss during USD parsing.

## [0.2.5] - 2026-11-10
### Changed
- `ArticulationActuators`: replay graphable actuators with cached graphs to reduce per-step launch overhead.

## [0.2.4] - 2026-11-09
### Fixed
- Use Newton 1.8 drive and drive-state accessors in actuator authoring, parsing, and PID reset tests.

## [0.2.3] - 2026-10-29
### Changed
- Read articulation DOF state from the physics view in `step_actuators` to avoid per-step array copies.

## [0.2.2] - 2026-10-13
### Changed
- Remove the `isaacsim.test.utils` test dependency that only applied coverage.py NumPy workarounds.

## [0.2.1] - 2026-10-01
### Fixed
- Support Newton 1.6 drive classes throughout the actuator API, examples, and documentation.

## [0.2.0] - 2026-09-29
### Added
- `ArticulationActuators.from_actuators`: optionally accept a list of DOF names per `ActuatorConfig` to build one grouped actuator.

### Changed
- `_discover_and_build_actuators` batches compatible USD-authored actuators across DOFs and robot instances using Newton's `ModelBuilder`.
- `from_actuators` stores actuators in the supplied group order instead of DOF order

## [0.1.6] - 2026-08-05
### Changed
- Use `joint_target_q` / `joint_target_qd` on Newton actuator control adapters

## [0.1.5] - 2026-07-21
### Changed
- Migrated robot asset references from `Isaac/Robots/` to `Isaac/Robots_Multiphysics/` for the new multiphysics-ready USDA assets.

## [0.1.4] - 2026-07-07
### Changed
- Publish only actuator domain APIs; keep the Kit lifecycle class import-compatible but out of the supported Python API.

## [0.1.3] - 2026-07-02
### Fixed
- `ArticulationActuators.from_actuators` now accepts device argument instead of using the wp default device.

## [0.1.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings.

## [0.1.1] - 2026-04-30
### Added
- Lazy importing to improve startup time

## [0.1.0] - 2026-04-30
### Added
- Initial implementation
