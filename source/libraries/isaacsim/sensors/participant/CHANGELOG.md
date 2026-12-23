# Changelog

All notable changes to the `isaacsim.sensors.participant` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `make_participant()` (C++ `SensorParticipant::create()`) runs sensor providers at a fixed rate or in
  response to publications such as physics updates.
- The participant follows changes to enabled RenderProducts whose `isaac:sensor:host` matches its host and
  whose `isaac:sensor:provider` names a registered provider.
- Each RenderVar receives the latest output named by its `sourceName`. A sensor failure invalidates only its
  own outputs. A failed step invalidates all frames, and a reset applies to all providers.
- `SensorParticipantOptions` sets the participant's deadlines, wait and retry limits, and
  `maxMergedRowBytes`, the largest row merged across RenderVars (64 KiB by default). `make_participant()`
  takes them as keywords, such as `max_merged_row_bytes`, with times in seconds.
- The participant takes ownership of the providers even if creation fails. Supply fresh providers for each
  initialization.
