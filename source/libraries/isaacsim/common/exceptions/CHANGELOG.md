# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Python callers can catch or raise `StatusError` and inspect its `code` and `details`. `StatusCode`
  distinguishes cancellation, unavailable services, ambiguous writes and other simulation failures.
- On Linux, `isaacsim-common` includes the GNU runtime libraries `libstdc++.so.6` and `libgcc_s.so.1`.

## [7.0.0a1] - 2026-09-16

### Added

- `isaacsim::common::exceptions` provides custom Isaac Sim exceptions with descriptive `get...` C++ accessors.
- Bound Python exceptions expose their structured fields as idiomatic attributes.

### Changed

- The distribution metadata uses the canonical `isaacsim-common` project name.
