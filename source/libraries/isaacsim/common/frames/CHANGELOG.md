# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Identify frame data and metadata by render product and output with `frame_attribute` and
  `frame_metadata_attribute`. Decode frame metadata in Python with `decode_frame_metadata`.
- C++ producers can publish pixels, native image references or individual output errors. Frame
  publications retain the native images they reference.
