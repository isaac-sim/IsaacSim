# Changelog

## [1.0.5] - 2026-12-13

### Fixed

- Include third-party license notices in the Linux ARM64 extension archive.

## [1.0.4] - 2026-07-20
### Changed
- Renamed C++ headers from `.h` to `.hpp`; update downstream include directives.

## [1.0.3] - 2026-06-26
### Changed
- Hide the Kit lifecycle extension class from the generated public Python API.

## [1.0.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [1.0.1] - 2026-04-08
### Fixed
- Fix class name exposed in __init__.py file

## [1.0.0] - 2026-04-07
### Added
- Initial release as **isaacsim.node.examples** (renamed from `isaacsim.bridge.core`).
- TCP/IP sample OmniGraph nodes (no extra IPC libraries): **SimpleSendSimulationClockCpp/Py** (client, int64 LE) and **SimpleReceiveExternalStepCpp/Py** (server, uint32 LE, non-blocking recv).
- **SimpleSendSimulationClockCpp/Py:** `timeNanoseconds` input removed; `simulationTime` (`double`, seconds) matches **Isaac Read Simulation Time** for direct wiring. Wire payload is int64 LE nanoseconds after `llround`/`round` (no separate offset input).
- Tutorial TCP helper scripts merged into ``python/scripts/tcp_tutorial_playback_bridge.py`` (playback tick: step in / clock out per frame); removed separate clock listener and one-shot step client scripts.
- C++ headers live under `plugins/isaacsim.node.examples/` (no top-level `include/`).
