# Changelog

## [0.2.0] - 2026-10-30

### Added
- Show recorded channels, live input availability, frame counts, and the full output path.

### Changed
- Use shared Isaac Sim controls, clearer recording actions, and a separate Advanced section for backend settings.
- Separate recording and replay resource ownership from widget rendering, including cancellation and stale-event handling.

### Fixed
- Count episodes from recorder events and ignore updates that arrive after the window is destroyed; log, rather than swallow, replay and recorder cleanup failures.
- Dispatch recorder lifecycle updates to the UI loop even when events arrive from worker threads.

## [0.1.5] - 2026-08-23
### Changed
- Subscribe to stage closing through Events 2.0 instead of the deprecated stage event stream.

## [0.1.4] - 2026-06-29
### Changed
- Stop publishing the Kit lifecycle class while retaining the panel and window APIs.

## [0.1.3] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings.

## [0.1.2] - 2026-05-01
### Changed
- Updated UI tests to use shared menu interaction helpers for more robust CI execution.

## [0.1.1] - 2026-04-27
### Added
- UI tests for window lifecycle and the capture / replay flow.
- **Pose Backend** dropdowns (`usd` / `usdrt` / `fabric`): record-side above

## [0.1.0] - 2026-04-22
### Added
- Initial release: standalone *Episode Recorder* window (Tools > Replicator) for recording and replaying sessions produced by `isaacsim.replicator.episode_recorder`.
