# Changelog

All notable changes to the `isaacsim.sensors.outputs` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `read_output_frames()` (C++ `readOutputFrames()`) reads sensor frames from RenderVars in a context,
  simulation view or World State. Use `OutputSelection` to choose fields for each RenderVar.
- Each frame reports its capture interval in nanoseconds and the status of its outputs. A malformed RenderVar
  returns an error without preventing reads of other frames.
