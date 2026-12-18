# Changelog

## [1.2.1] - 2026-11-13

### Fixed
- Retain validation-worker process ownership until process-group cleanup completes.

## [1.2.0] - 2026-11-12

### Changed
- Resolve selector-based SimReady profiles, features, and capabilities with the tier contract resolver.
- Offer the `Robot-Body` and `Robotics-Prop` profiles as Robot Assets and Props, and show the robotics profiles by default.

### Fixed
- Hide profile versions whose required contracts come from tiers that are not installed.
- Scroll long optional-feature lists so they cannot push the results and details panels out of the window.
- Label the validate button **Validate Props** for the `Robotics-Prop` profile.

## [1.1.0] - 2026-11-02

### Added
- Expose shared profile selection and isolated saved-asset validation with configurable automatic JSON reports.
- Add attached profile search, live validation progress, status icons, and a dedicated result details panel.
- Use shared Kit glyphs and native controls for profile search, browsing, status, and validation actions.

### Fixed
- Keep worker request and report files private, and validate owned process groups before bounded tree shutdown.
- Fit the initial floating window inside the application and default to Robot Assets when available.
- Refresh feature counts when switching profiles with no optional controls.
- Dismiss the profile popup on outside clicks inside a modal Save review.

## [1.0.2] - 2026-09-16
### Changed

- Point the "Open requirement docs" base URL at SimReady Foundation 2026.06.0.

## [1.0.1] - 2026-09-11
### Fixed

- Fix Isaac profile discovery in packaged containers.

## [1.0.0] - 2026-08-10
### Added

- Add profile-driven validation for the current stage and selected USD assets.
