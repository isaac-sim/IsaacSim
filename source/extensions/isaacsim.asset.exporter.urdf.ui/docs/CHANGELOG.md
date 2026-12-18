# Changelog

## [1.1.0] - 2026-10-27
### Added
- Add dropdowns for every root variant set, each defaulting to its current stage selection.
- Add a **Variant Root Prim Path** option that defaults to the stage default prim independently of the articulation root.
### Fixed
- Preserve selected variants when the root field reports the unchanged default root.
- Refresh variant dropdowns when parent selections expose nested variant sets.
- Compute PhysX mass properties after the selected variants are composed.

## [1.0.7] - 2026-10-26
### Changed
- Add a **Make URDF 1.0 Compatible** export option while keeping URDF 1.2 as the recommended default.

## [1.0.6] - 2026-08-14
### Fixed
- Preserve temporary PhysX-computed mass properties until URDF conversion completes.

## [1.0.5] - 2026-07-21
### Changed
- Migrated robot asset references from `Isaac/Robots/` to `Isaac/Robots_Multiphysics/` for the new multiphysics-ready USDA assets.

## [1.0.4] - 2026-07-07
### Changed
- Use supported package-root imports for cross-extension APIs.

## [1.0.3] - 2026-06-26
### Changed
- Hide UI implementation classes from the generated public Python API.

## [1.0.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [1.0.1] - 2026-04-14
### Fixed
- Fixed issue with UR10e test asset path

## [1.0.0] - 2026-03-23
### Added
- Initial version: UI split from isaacsim.asset.exporter.urdf
