# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `resolve_paths()` expands prim path patterns. Use `have_applied_schemas()` to check each prim for all
  requested schemas or `count_applied_schemas_in_prim_range()` to count matches in each subtree.

### Changed

- Import `setup()` from `isaacsim.physics_engines.runtime` in place of `isaacsim.physics_engines.ovstage`.
  It registers the Isaac robot schema and initializes support for the installed physics engines.
- Use `isaacsim.usd.ovstage.get_stage_pointer()` in place of `get_native_handle()`.
  Getting a pointer no longer registers the stage.

### Removed

- `lookup_stage()` and `as_native_handle()`. Use `isaacsim.usd.ovstage.borrow_stage()` to access a stage
  through its pointer.

## [7.0.0a1] - 2026-09-16

### Added

- An idempotent `setup()` facility exposes OVStage's private Python and native runtimes without modifying the
  process-wide `pxr` package.
- `get_native_handle()` bridges APIs that consume an OVStage native address.
- `lookup_stage()` returns the Python Stage associated with a handle from `get_native_handle()`.
- `as_native_handle()` normalizes integer handles and nanobind `void*` capsules (`nb_handle`) used when C++ invokes
  Python `initialize` callbacks.

### Changed

- The shared `isaacsim-physics-engines` distribution includes the OvPhysX, Newton, and OVStage providers, depends on
  `isaacsim-physics`, and builds with `scikit-build-core>=1.0.3`.
