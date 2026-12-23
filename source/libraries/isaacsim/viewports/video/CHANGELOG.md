# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `VideoEncoder` encodes frames as H.264 with NVENC or VP8 with libvpx. Neither option requires FFmpeg.
- `WebRtcSession` answers a WebRTC offer and streams the latest capture. Use `statistics()` to check the
  codec, encoder, connection state and bitrate.
