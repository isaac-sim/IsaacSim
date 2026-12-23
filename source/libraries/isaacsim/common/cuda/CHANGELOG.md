# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `CudaRuntime` loads the driver on demand and reports failures when CUDA is unavailable. Python callers
  can check availability, count devices and identify integrated GPUs.
- `get_toolkit_library_candidates()` lists CUDA runtime and nvJPEG library locations, including environment
  overrides and NVIDIA Python wheels.
