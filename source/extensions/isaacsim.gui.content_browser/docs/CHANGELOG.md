# Changelog

## [0.5.2] - 2026-12-09
### Fixed
- Restore the Isaac Sim collection when the Content Browser is rebuilt after startup.

## [0.5.1] - 2026-08-26
### Fixed
- Show configured folders with the same final name in the Isaac Sim collection.

## [0.5.0] - 2026-08-24
### Added
- Add the Isaac Sim asset collection to File > Open dialogs.

### Changed
- Use the current File Picker collection API without the deprecated protocol argument.

## [0.4.3] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [0.4.2] - 2026-05-28
### Added
- Added the Robot Multiphysics folder

## [0.4.1] - 2026-05-05
### Changed
- Use `omni.simready.content.browser` default settings instead of overriding them.

## [0.4.0] - 2026-04-02
### Changed
- Resolve content browser folder paths relative to `persistent.isaac.asset_root.default` instead of hardcoding full URLs
- Add `isaacsim.storage.native` as a dependency

## [0.3.3] - 2026-03-30
### Changed
- Update USD Search API endpoint

## [0.3.2] - 2026-03-06
### Changed
- Update omni.simready.content.browser settings

## [0.3.1] - 2026-03-04
### Changed
- Add SimReady folder

## [0.3.0] - 2026-03-04
### Changed
- Add Overview.md, python_api.md, SETTINGS.md and update docstrings

## [0.2.1] - 2026-03-02
### Changed
- Update assets path to 6.0 staging

## [0.2.0] - 2026-02-18
### Added
- New `omni.simready.content.browser` extension for Simready asset search

## [0.1.19] - 2026-01-09
### Changed
- Update assets path to development

## [0.1.18] - 2025-12-12
### Fixed
- Fix getting carb settings api for protocol designation

## [0.1.17] - 2025-12-10
### Changed
- OMPE-73961: Fix missing icon error in isaac content browser.

## [0.1.16] - 2025-12-07
### Changed
- Update description

## [0.1.15] - 2025-12-05
### Changed
- OMPE-72905: Revert the protocol for it works in current isaac version.

## [0.1.14] - 2025-12-02
### Changed
- OMPE-72905: Fix the navigate issue caused by wrong protocol.

## [0.1.13] - 2025-12-01
### Changed
- Update assets path to 6.0 staging

## [0.1.12] - 2025-11-07
### Changed
- Update to Kit 109 and Python 3.12

## [0.1.11] - 2025-10-10
### Changed
- Update assets path to production

## [0.1.10] - 2025-09-05
### Changed
- Update assets path to staging

## [0.1.9] - 2025-07-25
### Changed
- Update assets path to production

## [0.1.8] - 2025-05-22
### Changed
- Update copyright and license to apache v2.0

## [0.1.7] - 2025-05-22
### Changed
- Fix for empty entry paramtere when building ui

## [0.1.6] - 2025-05-20
### Changed
- Fixed empty paramter error in _on_file_change_event

## [0.1.5] - 2025-05-20
### Changed
- Update assets path to staging

## [0.1.4] - 2025-05-16
### Changed
- Make extension target a specific kit version

## [0.1.3] - 2025-05-10
### Changed
- Cleanup extension.toml

## [0.1.2] - 2025-04-21
### Changed
- Minor cleanup

## [0.1.1] - 2025-04-18
### Changed
- Updated to match new kit content window api for adding S3 buckets

## [0.1.0] - 2025-04-04
### Added
- Initial version of Isaac Sim Content Browser
