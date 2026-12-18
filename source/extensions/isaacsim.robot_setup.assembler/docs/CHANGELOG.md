# Changelog

## [3.3.11] - 2026-12-01

### Fixed
- Create the scene assembly working layer in a private temporary directory so assembling works when the current working directory is read-only.

## [3.3.10] - 2026-10-30

### Fixed
- Keep the menu check mark in sync with window visibility.

## [3.3.9] - 2026-10-02
### Fixed
- Reject articulated attachments without a base articulation before editing the stage, excluding the attachment subtree from base-root lookup.
- Report validation errors from Assemble and Simulate while preserving editable assembly controls.
- Document Physics variant selection in the UR10e assembly tutorial.

## [3.3.8] - 2026-09-29
### Added
- `RobotAssembler.resolve_joint_body_path()` returns the rigid body a joint body target binds to.

### Fixed
- Assembling onto a mount frame with no rigid body at or above it now raises `ValueError` instead of producing an articulation that silently exposes only the base robot's degrees of freedom.
- `begin_assembly()` validates both mount frames before editing the stage, so a rejected assembly leaves no session sublayer behind.
- An empty mount frame is now rejected with an explanatory error; automatic mount frame creation was never implemented.

## [3.3.7] - 2026-09-22
### Fixed
- Keep finalization and rollback in one event-loop turn to preserve unrelated queued stage edits on save failure.
- Author saved assembly payloads in the requested variant even when the session overrides its selection.
- Hide previous assembly variants only for the active session and restore them on cancellation.
- Await durable saves, report failures in the UI, and retain failed sessions for retry or cancellation.
- Preserve saved assembly payloads when a new assembly is cancelled or fails to begin.

## [3.3.6] - 2026-07-29
### Removed
- Remove unused bundled font assets.

## [3.3.5] - 2026-07-21
### Changed
- Migrated robot asset references from `Isaac/Robots/` to `Isaac/Robots_Multiphysics/` for the new multiphysics-ready USDA assets.

## [3.3.4] - 2026-07-07
### Changed
- Use supported package-root imports for cross-extension APIs.

## [3.3.3] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [3.3.2] - 2026-05-12
### Changed
- Made `assemble_rigid_bodies` and `create_fixed_joint` private (`_assemble_rigid_bodies`, `_create_fixed_joint`)
- Added Python type annotations across module, UI, and tests
- `RobotAssembler.__del__` no longer calls `reset()`/`cancel_assembly()`; finalizers must not touch USD or schedule coroutines because the event loop and `omni.usd` context may already be torn down. Callers needing in-flight teardown must invoke `reset()` explicitly.
- Variant payloads written by `RobotAssembler.begin_assembly` / `finish_assemble` are now stored under `payloads/<variant_set>/<variant_name>.usd` (relative to the base robot asset) instead of `configuration/<variant_set>_<variant_name>.usd`. The variant-set name now acts as a subdirectory rather than a filename prefix, and the source asset's stem is no longer prepended in direct-edit mode. The destination directory is created automatically when assembling directly on the source asset.

### Fixed
- `RobotAssembler.cancel_assembly()` no longer raises `AttributeError: 'RobotAssembler' object has no attribute '_assembly_identifier'` when called on a fresh instance or before `begin_assembly()`. `reset()` now initializes the assembly sublayer state (`_assembly_identifier`, `_local_assembly_identifier`, `_assembly_layer`, `_direct_edit`, `_variant_set`, `_variant_name`) so the cancellation guard clause is safe to evaluate at any time. Covered by `test_robot_assembler_cancel_on_idle_instance_is_noop`.

## [3.3.1] - 2026-03-06
### Fixed
- Clear assets-loaded and physics subscriptions when window is hidden to avoid callbacks running while the panel is not visible

## [3.3.0] - 2026-03-04
### Changed
- Added Overview.md, python_api.md and updated docstrings

## [3.2.0] - 2025-12-16
### Changed
- Migrate extension implementation to core experimental API

## [3.1.5] - 2025-12-16
### Changed
- Consume Asset Changed events for UI update

## [3.1.4] - 2025-12-15
### Changed
- Fix event name usage.

## [3.1.3] - 2025-12-05
### Changed
- Migrate to Events 2.0.

## [3.1.2] - 2025-10-27
### Changed
- Make omni.isaac.ml_archive an explicit test dependency

## [3.1.1] - 2025-10-18
### Changed
- Remove extra carb settings from tests

## [3.1.0] - 2025-10-17
### Changed
- Migrate PhysX subscription and simulation control interfaces to Omni Physics

## [3.0.11] - 2025-10-01
### Fixed
- Issues with scenegraph instancing when fabric is disabled

## [3.0.10] - 2025-09-26
### Fixed
- Gripper placement when gripper base prim is not at the origin

## [3.0.9] - 2025-09-17
### Removed
- Deleted dead code

## [3.0.8] - 2025-07-07
### Fixed
- Correctly enable omni.kit.loop-isaac in test dependency (fixes issue from 3.0.7)

## [3.0.7] - 2025-07-03
### Changed
- Make omni.kit.loop-isaac an explicit test dependency

## [3.0.6] - 2025-06-26
### Fixed
- Fixed failed tests

## [3.0.5] - 2025-06-26
### Fixed
- Error messages when assembling robots

## [3.0.4] - 2025-06-25
### Changed
- Add --reset-user to test args

## [3.0.3] - 2025-05-31
### Changed
- Use default nucleus server for all tests

## [3.0.2] - 2025-05-19
### Changed
- Update copyright and license to apache v2.0

## [3.0.1] - 2025-05-16
### Changed
- Make extension target a specific kit version

## [3.0.0] - 2025-05-14
### Changed
- Update to use new robot schema
- Updated robot assembler API
- Updated UI
- Updated test cases

### Added
- Apply changes on Payloads and configurable with variants when assembling directly on source base robot.

### Removed
- Deprecated Script generation for robot assembler - new API should be straightforward to use.

## [2.1.13] - 2025-05-10
### Changed
- Enable FSD in test settings

## [2.1.12] - 2025-05-07
### Changed
- Switch to omni.physics interface

## [2.1.11] - 2025-04-09
### Changed
- Update all test args to be consistent

## [2.1.10] - 2025-04-04
### Changed
- Version bump to fix extension publishing issues

## [2.1.9] - 2025-03-26
### Changed
- Cleanup and standardize extension.toml, update code formatting for all code

## [2.1.8] - 2025-03-11
### Changed
- Switch asset root for tests to internal nucleus

## [2.1.7] - 2025-03-04
### Changed
- Update to kit 107.1 and fix build issues

## [2.1.6] - 2025-02-21
### Changed
- Temporarily using the old UR10e.usd asset for testing.

## [2.1.5] - 2025-01-27
### Changed
- Updated docs link

## [2.1.4] - 2025-01-26
### Changed
- Update test settings

## [2.1.3] - 2025-01-21
### Changed
- Update extension description and add extension specific test settings

## [2.1.2] - 2025-01-17
### Changed
- Temporarily changed docs link

## [2.1.1] - 2024-12-03
### Changed
- Isaac Util menu to Tools->Robotics menu

## [2.1.0] - 2024-10-31
### Changed
- Update Robot Assembler to use functions moved to isaacsim.core.utils.articulations
- Deprecate RobotAssembler.move_articulation_root()

## [2.0.2] - 2024-10-28
### Changed
- Remove test imports from runtime

## [2.0.1] - 2024-10-24
### Changed
- Updated dependencies and imports after renaming

## [2.0.0] - 2024-10-07
### Fixed
- Extension renamed to isaacsim.robot_setup.assembler.

## [1.5.1] - 2024-08-01
### Fixed
- Fixed test that failed due to changes in underlying UR10e asset on Nucleus server.  The test had an incorrect hard-coded path for the robot's Articulation Root.

## [1.5.0] - 2024-05-23
### Fixed
- Fixed bug where single robot checkbox in UI workflow had no effect when True.

## [1.4.0] - 2024-05-17
### Fixed
- Fixed bug with AUTO_CREATE_FRAME miscomputing local poses for rigid bodies.
- Removed option to AUTO_CREATE_FRAME for Articulations as it causes the attachment to fail.
- Fixed bug with computing fixed joint transforms to non-root robot links.
- Fixed bug where collision masking fails when base Articulation has an Articulation root nested under the top-level path.
- Fixed bug where JointStateAPIs were being overwritten when nesting prims on STOP and then assembling on the first frame of PLAY.  The fix is to simply set the values back to zero at the right moment.

### Added
- Added test cases for different placements of Articulation Roots.  This creates a matrix of possible configurations to support between two robots being attached.

### Changed
- Robot Assembler moves the Articulation Root of the attach robot to the top-level prim in the hierarchy while it is attached, and reverses this on detach.
- Stabilized result of set_fixed_joint_transform() by teleporting the robot to where physics will think it should go.

## [1.3.0] - 2024-05-14
### Fixed
- Fixed bug where attach frames for a robot can include its fixed joint (which causes a failed assembly) when the Articulation Root is on the fixed joint.
- Fixed bug where Articulation selection function can be called with an invalid prim path and cause a harmless (but visible) error.

## [1.2.0] - 2024-04-29
### Fixed
- Fixed bug where robot assembler could not list frames for assets that have Articulation roots on a link in the Articulation.

## [1.1.6] - 2024-02-02
### Changed
- Updated path to the nucleus extension

## [1.1.5] - 2024-01-18
### Changed
- Changed get_assets_root_path to get_assets_root_path_async for the unit tests

## [1.1.4] - 2023-12-11
### Fixed
- Fixed breaking test cases that loaded local USD assets with references to robots on Nucleus

## [1.1.3] - 2023-11-13
### Fixed
- Updated documentation link

## [1.1.2] - 2023-08-11
### Added
- Added index.rst for Sphinx autodoc

## [1.1.1] - 2023-08-08
### Fixed
- Switch from ui.Window to ScrollingWindow wrapper for extension because scrolling was broken

## [1.1.0] - 2023-07-12
### Added
- Added Test Cases for Robot Assembler python API

## [1.0.0] - 2023-07-06
### Added
- Initial version of Robot Assembler Extension
