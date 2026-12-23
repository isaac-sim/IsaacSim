# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Results report warmup timings and `lifecycle.warmup_ms` separately from measured samples and statistics.
- Set `capture_collector=True` with `save=True` to save native observations during warmup and measurement.

### Changed

- Benchmarks use `ovperf-collector` in place of `nvidia-ml-py` for process and GPU observations, and the package
  depends on `isaacsim-common`. A run fails when the collector is unavailable or incompatible.
- The result schema is now `result.v3`. Process CPU measurements exclude resource queries, so CPU results
  are not directly comparable with `result.v2`.

### Fixed

- GPU metrics exclude unrelated devices when the process is inactive. Results omit process VRAM when
  observations are unavailable and device VRAM on systems with unified memory.

## [7.0.0a1] - 2026-09-16

### Added

- `benchmark.measure()` provides named timing regions, and `benchmark.record()` records numeric sample values.
- Python benchmark authoring supports operation, subsystem, and workflow scopes.
- In-process execution provides warmup, calibrated operation batching, lifecycle management, validation, process,
  Kit-independent NVML GPU and VRAM, and simulation metrics, descriptive statistics, and optional atomic result
  reporting.
- `benchmark.run()` and `benchmark.run_async()` execute decorated targets from ordinary and async Python
  applications, with unique default result files, an environment-configurable output root, explicit output paths, and
  in-memory-only execution.

### Changed

- The distribution metadata uses the canonical `isaacsim-performance` name and includes Python 3.12 classifiers.
