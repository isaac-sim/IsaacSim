# Changelog

## [3.7.4] - 2026-12-14

### Fixed

- Perform worker-requested close attempts during the physics step to avoid accessing joints during teardown.

## [3.7.3] - 2026-12-13

### Fixed

- Include third-party license notices in the Linux ARM64 extension archive.

## [3.7.2] - 2026-12-04
### Fixed
- Resolve joints during the physics step when opening surface grippers from a worker thread.
- Keep queued gripper actions bound to the accepted joint, including when closing on a replacement attachment.

## [3.7.1] - 2026-09-29
### Added
- Test repeated-path batches and active-joint removal during asynchronous physics.

### Fixed
- Avoid blocking main-thread gripper calls on the asynchronous simulation completion notification.
- Bound asynchronous regression tests through native calls and executor cleanup; enable main-thread API coverage.
- Document the deprecated command alias argument.

## [3.7.0] - 2026-09-22
### Added
- Add undoable `CreateSurfaceGripperPrim` command.

### Fixed
- Synchronize API batches with physics and lifecycle callbacks while retaining independent-path parallelism.
- Defer reentrant prim notifications and release the Python GIL during native operations.
- Accept NumPy and Warp property arrays and validate batches before writing.
- Reject non-gripper prims and diagnose removed or changed prims.
- Support root-level gripper creation and correct command redo placement.
- Parallelize distinct batch paths while preserving repeated-path order and safe result writes.
- Remove invalid active attachments even when force limits are disabled or joints are settling.

## [3.6.3] - 2026-07-20
### Changed
- Renamed C++ headers from `.h` to `.hpp`; update downstream include directives.

## [3.6.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings.

## [3.6.1] - 2026-05-21
### Fixed
- `SurfaceGripperComponent` now defaults the joint forward axis to ``X`` everywhere (cache initialization, per-joint parse fallback, and `_getJointForwardAxis` out-of-range fallback) to match the ``isaac:forwardAxis`` schema default. The header docstring is updated accordingly. Previously the three C++ fallbacks returned ``Z`` while the schema default was ``X``, producing inconsistent behavior on attachments whose joint was missing the attribute.

## [3.6.0] - 2026-04-21
### Added
- Add `create_surface_gripper` public Python API as a direct replacement for the Kit command

### Deprecated
- Deprecate `CreateSurfaceGripper` Kit command in favor of `create_surface_gripper()`

### Changed
- Clean up `__init__.py` exports to only expose public API

## [3.5.0] - 2026-04-20
### Added
- `SurfaceGripper` OG node (`OgnSurfaceGripper`) gains explicit `Open` and `Close` execution-input pins alongside the existing `Toggle` pin. The OGN node version is bumped from 2 to 3.

### Changed
- `OgnSurfaceGripper.compute` now dispatches on the firing execution-state of each pin (`db.inputs.<pin> == omni.graph.core.ExecutionAttributeState.ENABLED`) rather than on truthiness, with `Close` taking precedence over `Open` and `Open` over `Toggle` when multiple pins fire in the same tick. Existing graphs that only wire `Toggle` retain their prior behaviour, but graphs that drive `Open` or `Close` now force the requested state unconditionally instead of relying on the toggle fallthrough.

## [3.4.3] - 2026-03-26
### Changed
- Moved Python binding module to `bindings/` subdirectory

## [3.4.2] - 2026-03-18
### Changed
- Update path of `isaacsim.core.utils` header file that has been relocated

## [3.4.1] - 2026-03-05
### Removed
- Remove unused and deprecated extension dependencies

## [3.4.0] - 2026-03-04
### Changed
- Added Overview.md, python_api.md and updated docstrings

## [3.3.7] - 2026-01-10
### Changed
- Transfer test cases to core_experimental (Warp-based APIs)

## [3.3.6] - 2025-12-07
### Changed
- Fix clang tidy issues in cpp code

## [3.3.5] - 2025-11-07
### Changed
- Update to Kit 109 and Python 3.12

## [3.3.4] - 2025-10-29
### Changed
- Performance Updates

## [3.3.3] - 2025-10-27
### Changed
- Make omni.isaac.ml_archive an explicit test dependency

## [3.3.2] - 2025-10-23
### Changed
- Update test cases to use Python's compliant regex when instantiating the view class

## [3.3.1] - 2025-08-30
### Changed
- Performance improvements

## [3.3.0] - 2025-08-30
### Added
- Added Option to Write or not to USD on simulation
- C++ Interface for batched updates

### Changed
- Made all possible processing threaded

## [3.2.7] - 2025-08-29
### Changed
- Renamed CARB profiling zones to include [IsaacSim] prefix

## [3.2.6] - 2025-07-07
### Fixed
- Correctly enable omni.kit.loop-isaac in test dependency (fixes issue from 3.2.5)

## [3.2.5] - 2025-07-03
### Changed
- Update extension unit tests to use tensor API from gripper view

## [3.2.4] - 2025-07-03
### Changed
- Make omni.kit.loop-isaac an explicit test dependency

## [3.2.3] - 2025-06-25
### Changed
- Add --reset-user to test args

## [3.2.2] - 2025-06-12
### Fixed
- Fix broken autodocs references in api.rst

## [3.2.1] - 2025-06-10
### Changed
- Remove unnecessary dependencies and imports

## [3.2.0] - 2025-06-06
### Changed
- Update source code to use ops from the experimental core utils extension

## [3.1.5] - 2025-06-03
### Changed
- Fix incorrect licenses and add missing licenses

## [3.1.4] - 2025-06-02
### Fixed
- Ensure Reset Gripper is called at the same time frame as the Open Command.

## [3.1.3] - 2025-06-01
### Changed
- Schema rename

## [3.1.2] - 2025-05-31
### Changed
- Use default nucleus server for all tests

## [3.1.1] - 2025-05-22
### Changed
- Update copyright and license to apache v2.0

## [3.1.0] - 2025-05-20
### Added
- Tensor API for surface gripper control

## [3.0.5] - 2025-05-16
### Changed
- Make extension target a specific kit version

## [3.0.4] - 2025-05-16
### Changed
- Update extension unit tests

## [3.0.3] - 2025-05-15
### Changed
- UsdUtilities.hpp was updated

## [3.0.2] - 2025-05-11
### Changed
- Enable FSD in test settings

## [3.0.1] - 2025-05-10
### Changed
- Remove internal build time dependency

## [3.0.0] - 2025-04-16
### Changed
- New Surface Gripper component for gripper schema.

## [2.0.13] - 2025-04-09
### Changed
- Update Isaac Sim robot asset path
- Update Isaac Sim robot asset path for the IsaacSim folder

## [2.0.12] - 2025-04-04
### Changed
- Version bump to fix extension publishing issues

## [2.0.11] - 2025-03-26
### Changed
- Cleanup and standardize extension.toml, update code formatting for all code

## [2.0.10] - 2025-03-05
### Changed
- Update extension codebase to adhere to isaac sim extension structure and file naming  guidelines

## [2.0.9] - 2025-03-04
### Changed
- Update to kit 107.1 and fix build issues

## [2.0.8] - 2025-02-21
### Changed
- Update style format and naming conventions in c++ code, add doxygen docstrings

## [2.0.7] - 2025-02-17
### Changed
- Updated docstrings, and code to match new isaac sim style guide

## [2.0.6] - 2025-01-21
### Changed
- Update extension description and add extension specific test settings

## [2.0.5] - 2024-12-03
### Changed
- Create menu to Tools->Robotics->Omnigraphs menu

## [2.0.4] - 2024-10-28
### Changed
- Remove test imports from runtime

## [2.0.3] - 2024-10-24
### Fixed
- Make extension OS specific

## [2.0.2] - 2024-10-24
### Changed
- Updated dependencies and imports after renaming

## [2.0.1] - 2024-10-14
### Fixed
- Minor fix from refactor

## [2.0.0] - 2024-09-27
### Changed
- Extension renamed to isaacsim.robot.surface_gripper

## [1.0.1] - 2024-04-01
### Changed
- Changed Dynamic Control Raycast into Physx scene query raycast.

## [1.0.0] - 2024-03-13
### Changed
- Extension refactored into multiple components.  See isaacsim.robot.surface_gripper.ui.

## [0.8.2] - 2024-03-07
### Changed
- Removed the usage of the deprecated dynamic_control extension

## [0.8.1] - 2024-03-04
### Changed
- Updated omnigraph nodes to use per instance state instead of internal state

## [0.8.0] - 2024-01-08
### Changed
- Moved header files to extension

## [0.7.0] - 2023-11-29
### Changed
- Location on the Menu reverted back to from Create->Isaac->End Effector

## [0.6.0] - 2023-11-20
### Changed
- Location on the Menu changed from Create->Isaac->End Effector to Create->Isaac->Robot.

## [0.5.0] - 2023-09-26
### Changed
- Updated ogn node to prevent issue where it would only call for close on first attempt.
- Automatically move gripper origin out of collision body, with a warning to tell how much to push it forward

## [0.4.1] - 2023-08-11
### Changed
- Updated ogn node prims types from bundle to ogn

## [0.4.0] - 2023-01-03
### Changed
- Update to new action based menu system

## [0.3.2] - 2022-12-01
### Fixed
- CreateSurfaceGripper command documentation update

## [0.3.1] - 2022-12-01
### Fixed
- CreateSurfaceGripper command .do() only returns the created prim and not a tuple

## [0.3.0] - 2022-10-27
### Added
- Moved surface gripper to Create -> Isaac -> End Effector menu
- More Robots, Environments to menu

## [0.2.0] - 2022-10-14
### Added
- Logic for keeping surface gripper attempting to close until it reaches some object

## [0.1.3] - 2022-09-07
### Fixed
- Fixes for kit 103.5

## [0.1.2] - 2022-05-10
### Changed
- Change Tests to use meters as distance unit

## [0.1.1] - 2022-05-03
### Added
- Surface Gripper Omnigraph Node

## [0.1.0] - 2021-07-31
### Added
- Initial version of extension
