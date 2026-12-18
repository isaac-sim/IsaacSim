# Changelog

## [0.2.4] - 2026-10-30

### Changed
- Open the tool directly from Tools > Robotics under its section separator.

## [0.2.3] - 2026-09-29
### Fixed
- Reuse viewport selection groups instead of registering new ones after each teardown, which drained the 255-group pool.
- Skip highlighting a body when no selection group is available, instead of colouring the viewport's default group.
- Use the group that already holds a body's colour when its focal icon is clicked, so the highlight no longer shows a stale colour or none.

## [0.2.2] - 2026-07-01
### Fixed
- Halt subtree traversal at nested `RigidBodyAPI` prims so a body's collision list, viewport highlight, and stage selection no longer include the geometry of child rigid bodies.

## [0.2.1] - 2026-03-06
### Fixed
- Deregister USD ObjectsChanged listener when window is hidden; re-register on show to avoid unnecessary stage traversals while the panel is not visible

## [0.2.0] - 2026-03-05
### Changed
- Added Overview.md, python_api.md and updated docstrings

## [0.1.0] - 2026-02-20
### Added
- Initial release of the Robot Self Collision Detector panel.
- Docks next to the Content window by default.
- Automatic robot detection from stage selection.
- **Check Collisions** enumerates all non-adjacent rigid body link pairs.
- Flat two-column TreeView with static "Rigid Body A" / "Rigid Body B" headers.
- **Filtered Pair** checkbox column to toggle `UsdPhysics.FilteredPairsAPI` per pair.
- Per-column sorting (A-Z / Z-A toggle) for all three columns.
- Search bar filtering across body names.
- Per-body **Select Collision Prim** button to inspect collision geometry in the Property panel.
- Viewport highlighting of selected pairs via session-layer display color overrides.
- Stage lifecycle handling (clears on stage close, listens for selection changes).
