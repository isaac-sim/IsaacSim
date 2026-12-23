# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Changed

- Optional `ovperf-collector` annotations replace the Carbonite profiling API. Use
  `isaacsim.common.profiling.ovpc` in Python or `ISAACSIM_PROFILE_CATEGORY` and
  `ISAACSIM_PROFILE_REGION` in C++ to mark regions for NVTX and duration recording.
  Install `isaacsim-common[profiling]` to get the matching collector.
- Native regions do nothing if the collector is absent or its major or minor version differs from
  the version used at build time.

### Removed

- The Carbonite-backed profiling API was removed: the C API (`Profiling.h`), the host attach API
  (`ProfilingHost.h`), the C++ `Zone` class and event functions, the `ISAACSIM_COMMON_PROFILE_*` macros and
  the Python `zone`, `profile`, `start` and `stop` functions. Replace zones, `ISAACSIM_COMMON_PROFILE_ZONE`
  and `ISAACSIM_COMMON_PROFILE_FUNCTION` with `ISAACSIM_PROFILE_REGION` in C++ or `ovpc.profile` in Python.
  Frame markers, values, instants, flows, thread names and the C API have no replacement.

## [7.0.0a1] - 2026-09-16

### Added

- Stable C, C++, and Python profiling events backed by an application-owned Carbonite profiler.
- Lazy zones, frame markers, numeric values, instants, flows, thread names, and safe host attach/detach.
- Lazy C++ convenience macros for profiling events, including explicit capture-mask variants.
- Explicit Python startup and shutdown for the packaged Carbonite profiler.
- Production-only CMake configurations support `BUILD_TESTING=OFF`.

### Changed

- The distribution metadata uses the canonical `isaacsim-common` project name.
