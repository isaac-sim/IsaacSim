# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `WorldState` reads and writes stage values by publication ordinal. It supports reusable queries,
  batched attributes, per-row publication ordinals and reads of changes over a range of ordinals.
  Filtered selections use the stage's current structure, even when reading an earlier ordinal.
- `make_usd_animation` plays time-sampled USD animation before physics and rendering. Playback
  starts at the stage's authored start time unless the caller overrides it.
- Import robot, physics, sensor and rendering schemas. Read and edit property metadata, relationship
  targets (`getPrimRelationshipTargets`, `setPrimRelationshipTargets`), local and world transforms,
  and clone runtime subtrees. `getPrimTypeHierarchy` and `getSchemaHierarchy` report schema ancestry.
- Physics engines register their population descriptions with `registerPopulation` and
  `unregisterPopulation`. `applyPopulation` populates a registered description into a stage imported
  from USD, and `getAppliedPopulations` lists those applied. `registerBundledSchemas` registers the
  bundled USD schemas for code that populates a native stage of its own.
- C++ `createSimulationStage()` (`isaacsim/usd/ovstage/StageConvention.hpp`) creates an empty stage with
  Z up, meters and kilograms, as simulations require. `checkSimulationStage()` checks a stage against
  that convention.
- `declared_strings()` (Python) lists the string attributes that Isaac's schemas declare.
  `getStoredPrimAttributeTypeName` names the layout in which an attribute is stored.
  `get_stage_pointer` and `borrow_stage` (Python) expose a stage to other OVStage bindings.

### Changed

- `isaacsim.foundation.usd.ovstage` moved to `isaacsim.usd.ovstage` in `isaacsim-usd`, without a
  compatibility alias. Include headers from `isaacsim/usd/ovstage/`, use the `isaacsim::usd::ovstage`
  namespace and `ISAACSIM_USD_OVSTAGE_API`, and link C++ clients against `isaacsim::usd-ovstage`.
  Python uses the `ovstage` package's native runtime.
- Importing USD with `openStage` or `importStageFromString` no longer populates physics data on its
  own. Physics data comes from the population descriptions that physics engines register. A
  simulation populates an engine registered after the import when it first starts.
- The string attributes that Isaac's schemas declare, such as `isaac:description`,
  `isaac:namespace` and `omni:sensor:modelName`, read as `string` or `string[]` instead of `uint64`
  dictionary ids. Writes still take `uint64` ids.
- Attribute names that start with `isaacsim:input:` are reserved for simulation input. Authoring
  functions throw `std::invalid_argument`, `WorldState` writes refuse them, and opening or importing USD
  that authors one fails.
- On Linux, importing `isaacsim.usd.ovstage` first loads the newest `libstdc++.so.6` among the
  `isaacsim` packages and OVStage's bundled copy, so native dependencies that need a newer C++
  runtime still load afterwards.
- `createPrimAttribute` declares a type without assigning a value. Use `hasPrimAttributeValue` to
  check whether an attribute has a value.
- `getPrimAttributeValues` rejects arrays of different lengths instead of padding them with zeros.
  Read stored values separately from schema defaults of a different type to avoid incorrect results.

### Removed

- `createPrimAttribute` no longer accepts the non-USD type names `point2f`, `point2d`, `vector2f`
  and `vector2d`. Use `float2` or `double2`.

### Fixed

- `getPrimAttributeNames()` lists the prim's authored and populated values instead of always
  returning an empty list, and throws `PrimPathError` for a missing prim.
  `getPrimAttributeTypeName()` names an attribute's type instead of always returning an empty string.
- Numeric array writes use one array per prim along the first axis and reject incompatible shapes.
  Numeric writes convert values to the attribute's stored type instead of reinterpreting their bytes.
  Boolean and half-precision attributes retain their bool and float16 types.
- A prim's `extent` reads as `float3[]` of shape (prims, 2, 3), as in OpenUSD, instead of six doubles.
- Concurrent edits to the same stage no longer lose or reorder writes.

## [7.0.0a1] - 2026-09-16

### Added

- Windows packages install the OVStage plugin and USD schema trees beside the module binary.

## [7.0.0a1] - 2026-09-16

### Added

- A thin C++ wrapper over OVStage exposes stage lifecycle, prim authoring, schema queries, and attribute I/O through a
  stable ABI based on opaque `int64_t` stage handles and standard C++ types.
- Installed C++ headers contain the public wrapper API; OVStage helper code is a private implementation detail.
