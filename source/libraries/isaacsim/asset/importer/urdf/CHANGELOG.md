# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `URDFImporter` imports URDF 1.1 quaternion origins and URDF 1.2 joint limits. `URDFImporterConfig` controls
  OpenPBR material import and visual mesh decimation.
- The importer restores UDIM materials from exporter metadata and distinguishes authored joint limits from
  inferred or placeholder values when converting drives and mimic joints.

### Changed

- `URDFImporter` ships in the `isaacsim-asset` wheel instead of a Kit extension; the
  `isaacsim.asset.importer.urdf` import path is unchanged. The Kit extension remains on 6.x.

### Removed

- The deprecated `_urdf` compatibility wrapper. Use `URDFImporter` and `URDFImporterConfig`.

### Fixed

- Fixed-joint merging keeps merged child links as frames with their accumulated transforms, keeps geometry and
  joint orientations at a pitch near -pi/2, and respects `dont_collapse` on individual joints.
- Imported position drives keep zero damping and angular gain units when converted to MJCF actuators.
