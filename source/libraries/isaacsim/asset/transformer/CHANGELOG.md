# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim-asset` includes built-in rules and JSON profiles in `isaacsim.asset.transformer.rules`. Rules can
  route schemas to new layers, simplify meshes and convert drives between MuJoCo and PhysX.
- `isaacsim.asset.transformer.authoring` lets you inspect composition, plan edits and save selected changes to
  profile-defined layers. It checks revisions and provides recovery checkpoints without saving unrelated edits.
- `ExecutionReport.composition_errors` lists unresolved composition arcs. `composition_errors_truncated`
  indicates an incomplete search.

### Changed

- Diagnostics use `isaacsim.common.logging` and include tracebacks for failed rules.

### Fixed

- With `flatten_source=False`, exports preserve content from sublayers, references and payloads. The output
  still depends on the source layers.
- Failed exports no longer reuse stale output. Publication rolls back on failure and preserves unrelated files.
- Collecting assets preserves distinct files with the same name and handles Windows path aliases without losing
  textures.

## [7.0.0a1] - 2026-09-16

### Added

- The independently built `isaacsim-asset` wheel includes `isaacsim.asset.transformer`.

### Changed

- The `isaacsim-asset` distribution is a platform-independent pure-Python wheel.
