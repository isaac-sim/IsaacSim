# Changelog

## [1.0.6] - 2026-12-14

### Fixed

- Align the worker robot schema version lock with the bundled extension so application precaching succeeds.

## [1.0.5] - 2026-12-13

### Fixed

- Update the bundled Asset Retrieve worker lock for the repackaged Isaac Sim loop extension.

## [1.0.4] - 2026-12-11
### Fixed
- Align the worker robot schema version lock with the bundled extension so application precaching succeeds.

## [1.0.3] - 2026-12-10
### Changed
- Update the worker's loop runner dependency to match Isaac Sim.

## [1.0.2] - 2026-12-02
### Changed
- Stop locking `omni.usd.schema.physx` to an exact version in the worker app, so the worker uses the physics schema Isaac Sim ships instead of caching an older copy.

## [1.0.1] - 2026-12-01
### Security
- Use the OpenCV rc4 compute prebundle in the asset retrieval worker.

## [1.0.0] - 2026-11-12
### Added
- Retrieve assets from SimReady Central using the asynchronous SimReady Python API.
- Derive and validate optimized copies with the installed profiles.
- Package the client and isolated worker together in one extension.
