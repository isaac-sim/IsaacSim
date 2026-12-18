# Changelog

## [1.2.6] - 2026-10-30

### Fixed
- Keep the menu check mark in sync with window visibility.

## [1.2.5] - 2026-07-07
### Changed
- Use supported package-root imports for cross-extension APIs.

## [1.2.4] - 2026-06-29
### Changed
- Replace package-root star imports with explicit lifecycle imports.

## [1.2.3] - 2026-06-23
### Changed
- Replace `omni.physx.scripts.utils` (`setCollider`/`removeCollider`/`hasSchema`) usage with `isaacsim.core.experimental.utils.physics` helpers and direct USD schema checks; drop the `omni.physx` dependency

## [1.2.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [1.2.1] - 2026-04-08
### Fixed
- Fix mypy type error: add type annotation for `__all__`

## [1.2.0] - 2026-03-04
### Changed
- Added Overview.md, python_api.md and updated docstrings

## [1.1.7] - 2025-12-07
### Changed
- Update description

## [1.1.6] - 2025-11-28
### Changed
- Add missing docstrings

## [1.1.5] - 2025-05-19
### Changed
- Update copyright and license to apache v2.0

## [1.1.4] - 2025-04-04
### Changed
- Version bump to fix extension publishing issues

## [1.1.3] - 2025-03-26
### Changed
- Cleanup and standardize extension.toml, update code formatting for all code

## [1.1.2] - 2025-01-21
### Changed
- Update extension description and add extension specific test settings

## [1.1.1] - 2024-12-09
### Fixed
- Unit tests after renaming

## [1.1.0] - 2024-12-03
### Changed
- Renamed extension name to Physics API Editor, Isaac Util menu to Tools->Robotics menu,

## [1.0.1] - 2024-10-24
### Changed
- Updated dependencies and imports after renaming

## [1.0.0] - 2024-10-02
### Changed
- Extension renamed to isaacsim.util.physics.

## [0.1.4] - 2024-05-15
### Fixed
- Issue when applying collisions to prims that have no points

## [0.1.3] - 2024-02-07
### Fixed
- Slow performance when clearning physics apis on large scenes

## [0.1.2] - 2023-08-09
### Fixed
- Switch from ui.Window to ScrollingWindow wrapper for extension because scrolling was broken

## [0.1.1] - 2023-01-06
### Fixed
- onclick_fn warning when creating UI

## [0.1.0] - 2021-07-27
### Added
- Initial version of Physics Inspector
