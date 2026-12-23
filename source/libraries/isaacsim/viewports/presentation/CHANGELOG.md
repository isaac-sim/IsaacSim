# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `PresentationRegistry` and `negotiate()` select a presentation method based on deployment, consumer support
  and requested fidelity.
- `FrameEncoder` encodes JPEG or PNG images and supports optional GPU encoding with `NvJpegEncoder`.
- `SharedFrameBuffer` shares frames and depth between local processes. On Linux, `LocalTextureServer` shares
  native textures with authorized clients.
