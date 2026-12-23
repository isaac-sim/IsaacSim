# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Changed

- `HeightmapImporter` ships in the `isaacsim-asset` wheel instead of a Kit extension; the
  `isaacsim.asset.importer.heightmap` import path is unchanged. The Kit extension remains on 6.x.
- `HeightmapImporter` requires an explicit USD stage and no longer falls back to the current Kit stage. Pass
  the stage to the constructor: `HeightmapImporter(stage)`.
- Cell scales must be positive and finite. Ground planes use USD collision and visible mesh geometry without
  Kit or MDL materials.

### Fixed

- The ground plane is sized and centered from the terrain's transformed world-space bounds, including translated
  and scaled terrain.
