# Changelog

## [1.6.0] - 2026-11-10
### Added
- Add an optional Generate Thumbnail import setting that renders the imported asset in the background.

## [1.5.0] - 2026-10-06
### Added
- Add optional mesh decimation with a maximum mean error in millimeters.

## [1.4.7] - 2026-07-29
### Added
- Add an option to reference imported USDs into the current stage via `stage_utils.add_reference_to_stage`.

## [1.4.6] - 2026-07-16
### Changed
- Added ignore "ui.Menu item failed to become show for File in File/Import" error message in CI

## [1.4.5] - 2026-07-07
### Changed
- Use supported package-root imports for cross-extension APIs.

## [1.4.4] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings.

## [1.4.3] - 2026-05-18
### Added
- "Base Type" dropdown in the Options frame with three choices (Source / Fixed / Mobile) that drives the new tri-state `MJCFImporterConfig.fix_base` field.

## [1.4.2] - 2026-05-14
### Changed
- Updated unit test for the mass api changes

## [1.4.1] - 2026-04-22
### Fixed
- Multi-select import: build an independent `OptionWidget` / config / models per selected MJCF file so edits to one file's panel no longer bleed into another's settings

## [1.4.0] - 2026-04-22
### Changed
- Linting
- Robot Type dropbox
- UI for multi file selection and import

## [1.3.2] - 2026-04-21
### Changed
- Rename `test_command.py` to `test_commands.py` for consistency

## [1.3.1] - 2026-04-20
### Changed
- Updated treeview identifier to filebrowser_grid_view

## [1.3.0] - 2026-04-08
### Changed
- Added type annotations and improved docstrings

## [1.2.0] - 2026-03-31
### Changed
- Use shared ui library from isaacsim.gui.components
- Updated import for compare usd function

## [1.1.1] - 2026-03-21
### Fixed
- Fixed test setUp to call `super().setUp()`, ensuring menus are rebuilt before UI tests run so `File/Import` navigation succeeds on first test invocation

## [1.1.0] - 2026-03-04
### Changed
- Added scene import option to the UI

## [1.0.1] - 2026-02-26
### Changed
- Remove extension api doc

## [1.0.0] - 2026-01-01
### Changed
- Decoupled UI from the MJCF importer
- New UI design and interface
