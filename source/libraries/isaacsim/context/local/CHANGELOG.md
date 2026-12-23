# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `LocalContext` keeps client wrappers usable as a scene moves from OpenUSD authoring to OVStage
  simulation. `finalize()` requires Z-up, meters and kilograms. Resolve articulation indices by name
  again after finalization and after physics starts, since the order can change.
- `make_local_context(stage_id, backend)` borrows an open stage. The caller retains ownership.
- During playback, reads outside participants use published stage values. Untimed reads of engine
  fields by prim path can also access physics in the same process. Once paused, untimed reads use
  the live stage or engine. Timed reads use published state. Writes at an explicit time are rejected.
- Physics applies queued engine writes before its next step, even when the caller issued them while
  paused. An immediate read still sees the previous value. `run_command_statistics(stage_id)` counts
  pending, filed, coalesced, applied, failed and dropped commands.
