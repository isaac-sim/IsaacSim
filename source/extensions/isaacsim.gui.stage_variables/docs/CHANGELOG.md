# Changelog

## [1.1.2] - 2026-12-09

### Fixed
- Avoid rescanning layers for stage variables when physics updates numeric attribute values.

## [1.1.1] - 2026-11-23

### Fixed
- Normalize expected paths in stage-variable tests on Windows and release command-history stage references before deleting temporary USD files.

## [1.1.0] - 2026-11-20

### Added
- Add ROS Layer Setup to configure an existing graph layer as an optional ROS stage feature with undo and redo.

## [1.0.2] - 2026-11-18

### Fixed
- Hide stage-variable controls while the viewport stage has no root layer during stage replacement.

## [1.0.1] - 2026-11-15

### Fixed
- Use shared timeline utilities to require stopped simulation for stage-variable edits and prepare graphs before USD recomposition.

## [1.0.0] - 2026-11-04

### Added
- Curated boolean stage-variable toggles beside the viewport's physics selector, with Python registration and undoable root-layer edits.
- Discover registered variables used in expressions, including undefined variables guarded by `defined()`.

### Fixed
- Isolate the temporary USD recomposition repair, covering mixed defaults, undo/redo, and same-count sublayer replacements.
- Refresh available controls after payload loading/unloading and layer muting changes.
