# Changelog

## [0.5.4] - 2026-12-13

### Fixed

- Include third-party license notices in the Linux ARM64 extension archive.

## [0.5.3] - 2026-12-08
### Fixed
- `MobilityGenWriter.write_state_dict_segmentation`: save semantic ID frames as 16-bit PNGs on Pillow 13.

## [0.5.2] - 2026-11-06

### Added
- Added DD100 MobilityGen tutorial support with the existing ZED X sensor rig.

## [0.5.1] - 2026-10-29
### Fixed
- `MobilityGenWriter.write_state_dict_depth`: save 16-bit inverse depth PNGs on Pillow 13.

## [0.5.0] - 2026-09-29
### Added
- Add replay write-interval tracking and separate rendered and written frame counts.

### Fixed
- NuRec replay preserves requested RGB and depth flags instead of forcing RGB-only output.

## [0.4.0] - 2026-09-15
### Added
- Add separate state accessors, storage, and readers for instance ID segmentation, including legacy recording support.

### Fixed
- `MobilityGenCamera`: use the supported fast annotator and keep instance ID frames separate from semantic segmentation.
- Preserve uint32 instance IDs losslessly, remove stale instance ID outputs before replay, and load only common state
  when replaying.

## [0.3.0] - 2026-09-01
### Added
- `Module.missing_modalities`, `Module.named_missing_modalities`, and `Module.format_missing_modalities`: report the modalities a module could not capture during the last `update_state()`.
- `clear_replay_outputs`, `discard_step_common`, `format_dropped_steps`, `is_in_place_replay`, and `MAX_RENDER_RETRIES`: the replay output and drop-policy helpers both replay scripts share, exported so they are written and tested once.

### Changed
- `MobilityGenCamera.update_state`: clear the buffers of a modality whose annotator returned no frame, rather than leave the previous one for the writer to re-serialize as a byte-identical duplicate under a moved pose. Applies to RGB, to an RGB buffer in neither layout the camera reads, and to a camera prim that has gone invalid, which clears its pose along with its images.
- `replay_directory.py` / `replay_directory_for_nurec.py`: re-render an incomplete step up to 3 times, then drop it whole — images and common `.npz` — so every recorded step keeps exactly one image per modality. Such a replay is shorter than its source recording (a legal index gap, as with `--render_interval` above 1), logs the dropped step indices, and exits non-zero.

## [0.2.14] - 2026-08-31
### Fixed
- Keyboard teleoperation: held movement keys stay held instead of stuttering under X11 key auto-repeat.

## [0.2.13] - 2026-08-17
### Changed
- `setup_for_replay`: raise when a stage's launch prerequisites are unmet, rather than returning a flag and letting rendering proceed into a native crash. Callers catch it to decide; `replay_directory.py` and `replay_directory_for_nurec.py` skip that recording and exit non-zero.

### Fixed
- Export `Point2d`, already the parameter and return type of `OccupancyMap.pixel_to_world`.
- `OccupancyMap`: write the ROS YAML `origin` as a sequence, not a tuple repr that reloaded as a string and broke `pixel_to_world_numpy`. `origin` is now normalized at construction.
- `MobilityGenRobot.write_replay_data`: name the missing state buffers instead of raising `TypeError`.
- `OccupancyMap.from_ros_yaml`: name the missing image and the YAML that references it when the map image cannot be opened.

## [0.2.12] - 2026-07-31
### Changed
- `adding_a_robot.md`: document the `build_policy()` hook that `PolicyMultiSensorRobot` now requires, replacing the removed `policy_class` attribute and its policy-controller classes.

## [0.2.11] - 2026-07-15
### Changed
- Reduce coupling to `pxr`/`omni`/`kit` by routing prim creation, visibility, and path joins (via the new validated `join_prim_paths`) through `isaacsim.core.experimental.utils`, and dropping the unused `omni.kit.usdz_export` and `isaacsim.asset.gen.omap` dependencies (no functional change).

## [0.2.10] - 2026-06-12
### Fixed
- `occupancy_map`: defer the `cv2` import to first use.

## [0.2.9] - 2026-06-10
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [0.2.8] - 2026-06-09
### Added
- Teleop support for NuRec scenes with SPG (PPISP): the chase viewport renders through the scene's authored PPISP graph.

### Changed
- Depend on `isaacsim.replicator.nurec_utils`, deduplicating the local NuRec utilities.

## [0.2.7] - 2026-06-07
### Added
- `collect_input()` (exported): caches a scene into a recording — `.usdz` byte-copied whole; `.usd`/`.usda`/`.usdc` collected via `omni.kit.usd.collect`.
- `RecordingSession`: headless build-and-record control extracted from the UI, so recordings can be driven from a script.
- Volume NuRec detection (`OmniNuRecFieldAsset` / `omni:nurec:isNuRecVolume`), in addition to particle scenes.
- `replay_directory.py` options: `--warmup_frames`, `--max_frames`, `--skip_completed`, `--self_contained`.
- `OccupancyMap.from_ros_yaml` loads occupancy maps from Omniverse/URL paths via `omni.client`.
- Warn on NuRec replay when `render_rt_subframes` is below the recommended value.
- Tests for NuRec detection, `RecordingSession`, scene collection, and replay completion-marker validation.

### Changed
- Scene caching copies the input scene and its dependencies instead of flattening the stage (much faster for large scenes).
- Replay runs with multi-GPU rendering disabled.

## [0.2.6] - 2026-06-04
### Fixed
- `MobilityGenCamera.update_state`: guard depth/segmentation/normals/instance-id against empty annotator buffers (as RGB already is), avoiding a "tile cannot extend outside image" crash on replay.

### Removed
- Stale `multiGpu` disable from `[[test]]` args; the Kit 110.1.1 multi-GPU startup crash no longer reproduces.

## [0.2.5] - 2026-05-15
### Added
- `nurec_overrides` module exporting `is_nurec_stage` and `apply_nurec_replay_overrides`. Detects NuRec stages by traversing for `ParticleField` prims; when detected, forces replay flags to the supported subset (RGB only) and re-asserts `/rtx/rtpt/gaussian/skipTonemapping/enabled = False` so splat RGB matches the viewport. The RGB-only restriction and tonemap re-assert reflect the current state of NuRec support in Kit/Omniverse; non-RGB modalities and other render settings are gated here until they are addressed in future versions.
- `replay_directory.py`: invokes `apply_nurec_replay_overrides` after each `load_scenario` so per-recording flag overrides take effect before render-product attachment.

## [0.2.4] - 2026-05-13
### Fixed
- Broken texture/material references on replay when the source scene uses external assets — recordings are now self-contained.
- Windows test failures caused by leaked `np.load` mmap handles blocking tempdir cleanup.

## [0.2.3] - 2026-05-08
### Fixed
- `KeyboardButton._event_callback` and `KeyboardDriver._event_callback`: return `True` for handled WASD key events so Kit's `carb.input` stops propagating them to focused `omni.ui` text fields. Fixes buffered keystrokes (e.g. `wwwwwwwwaaa`) appearing in text fields after teleoperation.

## [0.2.2] - 2026-04-28
### Fixed
- `Module.state_dict_common`: cache buffer list after first call; skip module-tree walk on subsequent steps.
- `MobilityGenWriter.write_state_dict_common`: offload npz disk flush to a background thread; bounded queue (`max_pending=8`) limits memory under back-pressure.
- `MobilityGenRobot.update_state`: cache PhysX joint-index and quaternion-reordering arrays; remove redundant `get_world_poses()` call.
- `MobilityGenRobot.get_pose_2d`: replace `quaternion_to_euler_angles().numpy()` with direct `np.arctan2` yaw, eliminating GPU→CPU sync per step.
- `MobilityGenRobot.get_pose_2d`: fix `NameError` for `np` (missing import).
- `OccupancyMap`: precompute `_freespace_mask_cache` at construction; eliminate duplicate `world_to_pixel_numpy` call in `check_world_point_in_freespace`.
- `GridPoseSampler.sample_px`: fix `ValueError: high <= 0` crash when selected grid block has no freespace; fall back to full-map uniform sampling.

## [0.2.1] - 2026-04-27
### Fixed
- Kit test runner failures: converted test classes from `unittest.TestCase` to `omni.kit.test.AsyncTestCase` so tests are awaitable
- `test_migrate_recording.py`: fixed `FileNotFoundError` by walking upward to locate `standalone_examples/` rather than using a hardcoded `parents[4]` offset that diverges between source and build layouts
- Suppressed expected `parse_sensor_entries` log errors in `stdoutFailPatterns.exclude` so intentional invalid-input tests don't trip the runner

## [0.2.0] - 2026-04-22
### Added
- `MobilityGenMultiSensorRobot` and `MobilityGenSensorRig` for YAML-driven multi-sensor robots; camera rendering is supported, other sensor types (lidar, IMU, radar) are discovered but not yet rendered
- `sensor_overrides.py` module with `save_sensor_overrides`, `apply_sensor_overrides`, and `log_camera_properties`
- Camera calibration overrides (intrinsics, distortion, extrinsics) made in the UI are persisted to `sensor_overrides.usda` at recording time and re-applied during replay
- `generate_sensor_rigs.py` script to discover sensor prims in a robot USD and scaffold `sensor_rig:` YAML blocks
- Added Overview, sensor_rig, module, and adding_a_robot documentation

### Changed
- `state/common/` steps now saved as `.npz` (named arrays) instead of `.npy` (pickled dict); use `migrate_recordings.py` to convert older recordings

## [0.1.1] - 2026-04-18
### Changed
- Added return type annotations, `from __future__ import annotations`, and imperative-mood docstrings

## [0.1.0] - 2026-02-25
### Added
- Initial version of MobilityGen extension migrated to use `isaacsim.core.experimental` API
- Replace `isaacsim.core.prims` with `isaacsim.core.experimental.prims` (`XformPrim`, `Articulation`)
- Replace `isaacsim.core.utils` stage/prim helpers with `isaacsim.core.experimental.utils` equivalents
