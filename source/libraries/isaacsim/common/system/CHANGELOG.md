# Changelog

## [Unreleased]

### Added

- Python callers can use `output_directory()` to clear a dedicated output directory before writing
  a new dataset with the same owner.

## [7.0.0a2] - 2026-12-21

### Added

- `SharedLibrary` loads or reuses a shared library, resolves symbols and exposes the native handle
  through `getNativeHandle()`. Load failures return an error without throwing an exception.
