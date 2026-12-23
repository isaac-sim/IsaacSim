# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Inspect schema declarations and fallback values, check API applicability, edit property metadata
  and attribute connections, and read local and world transforms.
- Register sensor and rendering schemas, including `IsaacSensorPublicationAPI`. Use
  `exportStageToString(stageId, layerStackOnly=true)` to merge only the root layer stack.

### Changed

- `isaacsim.foundation.usd.openusd` moved to `isaacsim.usd.openusd` in `isaacsim-usd`, without a
  compatibility alias. Include headers from `isaacsim/usd/openusd/`, use the `isaacsim::usd::openusd`
  namespace and `ISAACSIM_USD_OPENUSD_API`, and link C++ clients against `isaacsim::usd-openusd`.
  Standalone packages use OpenUSD 26.08.
- `addReferenceToStage` can leave a remote URL unresolved for the runtime to load. Local paths
  and `file://` URLs must still open as USD layers.

### Fixed

- `getPrimAttributeValues` rejects incompatible row shapes and mixed text and numeric values.
- `setPrimAttributeValues` checks the number of values and validates all prims, attributes and
  values before writing. Invalid input no longer leaves a partial edit.

## [7.0.0a1] - 2026-09-16

### Added

- Expose attribute-value presence and registered typed/applied schema hierarchy queries for selection evaluation.

- Windows packages install the OpenUSD plugin registry and the third-party schema trees beside the module binary.

## [7.0.0a1] - 2026-09-16

### Added

- A thin C++ wrapper over OpenUSD exposes stage lifecycle, prim authoring, schema queries, variant selection, and
  attribute I/O through a stable ABI based on opaque `int64_t` stage handles and standard C++ types.
- The packaged bindings support Windows.
- Installed C++ headers contain the public wrapper API; OpenUSD helper code is a private implementation detail.
