# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `PhysicsContext` gives client wrappers access to the active engine without a USD stage. Pass
  `stage_id` to `make_physics_context` to reject an engine attached to a different stage.
- Read or write multiple engine fields in a batch. Reads retain their own arrays on the engine's device.
  Single-field writes accept numeric arrays from other devices.
- Stage authoring and data access at an explicit time return `NOT_SUPPORTED`.
