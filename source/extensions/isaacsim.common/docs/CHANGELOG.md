# Changelog

## [8.0.0] - 2026-12-08

### Changed

- Ship a pure-Python compatibility layer that runs only inside Kit. `Logger` submits records to Kit's Carbonite logging with its channel as the source and follows only the global `/log/level` setting; `flush()` returns at once.
- The logging configuration names remain importable but raise `NotImplementedError` when used.
- `isaacsim.common.profiling.ovpc` provides only `profile`, which returns the function unchanged, and `InstrumentationMode`.

### Deprecated

- Deprecate the extension. `isaacsim.common.logging`, `isaacsim.common.profiling.ovpc` and `isaacsim.common.exceptions` each log one warning the first time a process imports them. Use `carb.log_*`, `carb.profiler.profile` and the built-in exception classes instead.

### Removed

- Remove the published `isaacsim-common` wheel, its native libraries and SDK, the Kit logging plug-in, and `ovperf-collector`.
- Remove the `math`, `cuda`, `frames`, `system` and `interfaces` packages, the `ovperf_collector` module, and every `isaacsim.common.exceptions` name except `IsaacSimException`.

## [7.1.0] - 2026-11-16

### Added

- Provide optional profiling through the published common runtime's `ovpc` facade.

## [7.0.0] - 2026-11-09

### Changed

- Load the common runtime from the published Isaac Sim 7.0 wheel.

### Removed

- Removed the Kit profiling adapter because the published runtime does not include `isaacsim.common.profiling`.

## [6.2.0] - 2026-08-31

### Added

- Added the `isaacsim.common.profiling` component with C, C++, and Python APIs for authoring profiling zones and events.

## [6.1.0] - 2026-07-17

### Changed

- Allow feature loggers to be constructed before the Kit logging adapter starts.

### Added

- Added the shared logging runtime and Kit logging backend integration.
