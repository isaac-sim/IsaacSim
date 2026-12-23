# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- C++ helpers validate prim paths and read children, strings and string lists through a context.

### Changed

- `isaacsim.foundation.utils` moved to `isaacsim.client.utils` in `isaacsim-client`. Link C++ clients against
  `isaacsim::client-utils`. Pass an `IContext` to prim and semantic labeling functions.
- Prim lookups distinguish missing prims from other read errors. Semantic labeling functions reject labels
  that are not lists of strings, and `remove_labels` writes only to prims that lose a label.

## [7.0.0a1] - 2026-09-16

### Added

- C++ and Python utilities for stage ID management, prim-related operations, semantic labeling,
  and thread-local backend selection.
- Generated Python stubs annotate cross-module stage APIs with `isaacsim.foundation.objects.Stage`.
