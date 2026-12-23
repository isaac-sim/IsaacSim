# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Native simulation participants can implement `IOrdinalParticipant` to read and publish stage data
  at specific ordinals. They can declare inputs and outputs, accept a separate output rate and
  report which attributes they wrote.

### Changed

- The transform journal can omit transforms written at the same ordinal. Read the remaining transforms
  from the stage.

## [7.0.0a1] - 2026-09-16

### Added

- `isaacsim.common.ovstage` defines the versioned transform-journal contract shared by OVStage producers and
  consumers.
