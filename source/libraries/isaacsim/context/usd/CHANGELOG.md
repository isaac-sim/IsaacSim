# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `make_usd_context` gives client wrappers a common interface to OpenUSD and OVStage. Use reusable
  queries to select prims, edit property metadata and relationship targets, and read and write transforms.
- Simulation stages must be Z-up with meters and kilograms as units. `make_scene_root_layer(scene)`
  preserves the source scene's axis, units, default prim and timeline when adding it as a sublayer.
- Read and edit authored rigid-body and articulation properties. During simulation, edits through
  `UsdContext` change the stage and may have no effect on the running physics engine.
