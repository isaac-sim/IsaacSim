# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `VisualizerManager` maintains a debug scene for each backend. Each owner can preview edits and commit them
  through a scene writer.
- `CommandLedger` prevents duplicate scene commands and lets callers share the result through a C++ receipt or
  Python future.
