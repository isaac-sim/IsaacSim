# Changelog

## [4.4.7] - 2026-12-04
### Fixed
- Loading readiness waits, up to 120 s or half its timeout, for the asynchronously initialized RTX renderer to attach and for the material library to finish its MDL cache, including when no render product is declared, then continues with a warning. This work no longer lands in the fixed warmup or in measurement.
- The boundary streaming drain no longer fails after 300 s when no declared product renders while paused (tick-rate sensors only): it waits up to 10 s, then records the unsettled boundary with a warning.

## [4.4.6] - 2026-11-23
### Fixed
- Keep texture streaming active while rendered benchmarks wait for loading with physics paused.

## [4.4.5] - 2026-11-20
### Changed
- Loading readiness defers the renderer streaming drain to the boundary after the fixed warmup when no declared product renders while paused (only RTX lidar and radar), as it already did for tick-rate cameras. Such products render nothing at a held time, so their streaming could not drain while paused. Sets with a camera or viewport product keep the paused drain.

### Removed
- `validation.Validator` and `validation.CoordinateValidator` (golden-image and historical-coordinate comparison), whose only user was the removed `benchmark_robots_nova_carter_ros2_validation.py` script. Benchmarks validate through `finish_validation` and the references that ship with them: robot end-state poses and joints, RTX lidar range statistics, and golden RGB only for the camera and scene-loading benchmarks.

### Fixed
- `capture_point_clouds` no longer waits for a render on each paused update. RTX lidar products render no frame while time is held, so without another rendering product, such as a viewport, the capture hit Replicator's 300 s render-wait limit and logged an error.

## [4.4.4] - 2026-11-20
### Fixed
- `validation_references`: artifact paths read from a validation report, and the reference and golden image paths a comparison opens, must resolve inside their run or reference directory; a `..` component, an absolute path, or a link that leads elsewhere is refused (`contained_path`). The reference update tool no longer copies files from outside a run into the repository.
- `tools/isaac/update_benchmark_references.py` writes each reference through an exclusively created temporary file and removes it if the write fails.

## [4.4.3] - 2026-11-20
### Fixed
- Overview now says that earlier versions started measuring after a short, unverified warmup, or none.

## [4.4.2] - 2026-11-18
### Changed
- `data/benchmark_profiles.json`: canonical `default` variants for `benchmark_sim_stability_nova_carter`, `benchmark_workflow_manipulation_vision_cumotion`, `benchmark_workflow_sdg_cosmos_writer`, and `benchmark_workflow_sdg_physics_randomization`, matching their new CI benchmark tests.
- `validation_report.RUNNER_FLAGS`: `--keep-data` (keeps a workflow benchmark's written data) no longer makes a run non-canonical.

## [4.4.0] - 2026-11-18
### Added
- `validation_report`: `finish_validation` and `run_validation` check each benchmark after measurement and write `validation.json`. Only the status scalars are uploaded as KPIs; arrays and images are artifacts.
- `validation_capture`: paused end-state capture of robot endpoints, PhysX raycasts, camera RGB, depth, and instance coverage, and RTX lidar and radar scans pinned to the measurement end.
- `validation_references`: hardware-agnostic comparison with the references that ship with the benchmarks (`standalone_examples/benchmarks/references/<benchmark>/<variant>/`), and calibration with per-metric limit floors and CPU-model and GPU-architecture groups. References are versioned with the scripts; to change them, regenerate and commit. A canonical variant fails without a matching reference; custom configurations report "configuration not referenced".
- `begin_validation` on the benchmark classes, and `validation_checks`, named canonical `variants`, `reference_parts`, and `render_sharing_split` in `data/benchmark_profiles.json`. `render_sharing_split` is the one documented exception to hardware-agnostic references: benchmark_camera keeps separate `alone` and `shared` goldens for camera 0, selected from the recorded per-product device masks, because the RTX Real-Time 2.0 radiance cache darkens indirect light for a render product that shares its GPU with another, until RTX fixes it.
- `capture_images(..., reference_products=...)`: reference artifacts for a fixed subset of cameras; benchmark_camera keeps a golden image only for camera 0.
- `tools/isaac/update_benchmark_references.py`: regenerates the references from CI pipelines or local runs and prints the changes and source runs.

### Changed
- Loading readiness hides the viewport overlays that RTX draws into every render product (grid, selection outline, light and camera gizmos, physics colliders), as Replicator does for a capture, and records them in the loading audit (`viewport_overlays`). Render products and validation captures show only scene content; the camera and scene_loading golden images no longer contain the grid.
- Timeline play, pause, and state queries use `isaacsim.core.experimental.utils.app` (new dependency) instead of `omni.timeline`; behavior is unchanged.

## [4.3.0] - 2026-11-17
### Added
- `finish_loading` (sync and async): paused loading readiness followed by a fixed, verified warmup, so every machine starts measurement in the same simulation state. Writes a per-run loading audit and fails on loading errors or physics stepping while paused.
- `fixed_step_start`: `initialize_simulation`, `play_fixed_updates`, and the start policy and verification helpers.
- `data/benchmark_profiles.json`: per-benchmark `start_mode` and `warmup_updates`.
- `workload_setup`: `viewport_products`, `set_articulation_defaults`, `read_graph_render_products`, `sequence_drive_graph`, and `prime_twist_command` setup helpers.

### Changed
- Standalone benchmarks start through `finish_loading`. Warmup that ran inside the measured phase now runs in loading, so benchmark-phase frame times drop (sharply for sensor benchmarks in short runs) and loading times rise; re-baseline KPI series.
- Benchmarks require synchronous rendering and the fixed-timestep run loop at the measurement boundary. Renderer streaming still busy after the warmup finishes with the timeline paused and physics held.
- `fully_load_stage` waits for USD loading to report idle instead of a frame-time heuristic.

### Removed
- The `benchmark_robots_nova_carter_ros2_async` and `benchmark_async_handshake_validation` tests and the `--async-render-handshake` benchmark option; async rendering during playback is unsupported.

### Fixed
- `PhysicsFrametimeRecorder`: exclude physics steps buffered before a phase (such as warmup steps) from its first measured sample.

## [4.2.6] - 2026-11-17
### Fixed
- `set_sync_mode`: set Kit's `/omni.kit.plugin/syncUsdLoads` setting again; the `/omni/kit/plugin/syncUsdLoads` path used since 4.2.2 is not read by Kit.

## [4.2.5] - 2026-09-22
### Fixed
- `BaseIsaacBenchmark.fully_load_stage`: raise `RuntimeError` instead of continuing silently when the stage fails to open.

## [4.2.4] - 2026-08-26
### Fixed
- Document OmniPerf's scalar-only custom measurements and warn when unsupported types are supplied.

## [4.2.3] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings, and update `python_api.md`.

## [4.2.2] - 2026-06-04
### Fixed
- Fixed malformed `syncUsdLoads` setting path in `set_sync_mode` (was `/omni.kit.plugin/syncUsdLoads`, now `/omni/kit/plugin/syncUsdLoads`) so synchronous USD loads are correctly forced.

## [4.2.1] - 2026-05-14
### Fixed
- Improved docstrings and return type clarity

## [4.2.0] - 2026-04-24
### Added
- `rtf_stability` data recorder: windowed real-time factor (sim time / wall time) with mean/stdev for stability analysis. Default wall window is 100 ms. Controlled with settings: `/exts/isaacsim.benchmark.services/rtf_stability/window_wall_ms`, `/exts/isaacsim.benchmark.services/rtf_stability/export_window_samples`.
- `rtf_stability` derived metrics: percent of windows within ±0.01/±0.10 of the phase mean windowed RTF
- Add support for running warmup frames when starting a benchmarking phase
- Add physics-step-interval recorder, track duration between physics update steps

### Changed
- Frametime metric sample trimming disabled by default

## [4.1.4] - 2026-03-30
### Changed
- Add multitick validation features (timestamp tolerance, golden directory management) to validation.py

## [4.1.3] - 2026-03-05
### Changed
- Fix api and docs syntax issues

## [4.1.2] - 2026-03-02
### Changed
- Add Overview.md, add python_api.md, add SETTINGS.md and update docstrings

## [4.1.1] - 2026-02-13
### Fixed
- Fixed validation tooling to correctly build the render product map

## [4.1.0] - 2026-02-02
### Added
- Public API properties for frametime recorders: `sample_count` and `samples` for direct recorder access

## [4.0.0] - 2026-01-28
### Added
- Decorator-based plug-in system for recorders using `@MeasurementDataRecorderRegistry.register()`
- `DEFAULT_RECORDERS` constant exported for customization in benchmark scripts
- Process-specific CPU tracking
- Main thread CPU tracking via single-core usage metrics (Mean/Min/Max)
- Support for selecting recorders via `recorders` list passed into `BaseIsaacBenchmark` instance

### Changed
- Merged `BaseIsaacBenchmark` and `BaseIsaacBenchmarkAsync` into unified core with shared logic
- Refactored data architecture: eliminated collector layer, one recorder per metric
- Report formatting: metrics ordered by category (Performance, Custom, Memory, CPU table, Frametime table)
- Recorder lifecycle: stop/collect from recorders that were started in a given phase

### Removed
- Legacy collector classes (`IsaacUpdateFrametimeCollector`)
- Wrapper layer between collectors and recorders
- Unused profiling, settings, and execution modules
- Removed support for passing in `gpu_frametime=True` into `BaseIsaacBenchmark` instance

## [3.5.2] - 2026-01-08
### Changed
- Migrate more events to Events 2.0.

## [3.5.1] - 2026-01-07
### Added
- Added "Num App Updates" metric to report the number of app update events per phase

## [3.5.0] - 2025-12-17
### Changed
- Migrate extension implementation to core experimental API

## [3.4.0] - 2025-12-09
### Changed
- Converted log statements to use logger for independent visibility control

## [3.3.5] - 2025-12-09
### Added
- Add error handling if set_phase() is called without a matching store_measurements()

### Removed
- Removed stop_recording_runtime arg to benchmark.store_measurements()

## [3.3.4] - 2025-12-07
### Changed
- Update description

## [3.3.3] - 2025-12-05
### Changed
- Migrate to Events 2.0.

## [3.3.2] - 2025-12-03
### Changed
- Remove TODOs.

## [3.3.1] - 2025-11-21
### Fixed
- Write privacy.toml file to temporary directory

## [3.3.0] - 2025-10-27
### Changed
- Get the CUDA device names using Warp API
- Make omni.isaac.ml_archive an explicit test dependency

## [3.2.0] - 2025-10-17
### Changed
- Migrate PhysX subscription and simulation control interfaces to Omni Physics

## [3.1.1] - 2025-09-26
### Changed
- Update license headers

## [3.1.0] - 2025-09-25
### Added
- Added coordinate validation tooling for position/orientation validation

## [3.0.6] - 2025-09-10
### Changed
- Moved all logging functionality to carb.log() module

## [3.0.5] - 2025-07-07
### Fixed
- Correctly enable omni.kit.loop-isaac in test dependency (fixes issue from 3.0.4)

## [3.0.4] - 2025-07-03
### Changed
- Make omni.kit.loop-isaac an explicit test dependency

## [3.0.3] - 2025-06-25
### Changed
- Add --reset-user to test args

## [3.0.2] - 2025-06-18
### Added
- Enabled multi-gpu frametime collection and reporting + average GPU frametime in mGPU setups

## [3.0.1] - 2025-06-18
### Removed
- Removed unused CPU load metrics

## [3.0.0] - 2025-06-16
### Added
- Created validation tooling for render product evaluation

## [2.8.5] - 2025-06-09
### Changed
- Removed unneeded default settings for omni connection

## [2.8.4] - 2025-05-31
### Changed
- Use default nucleus server for all tests

## [2.8.3] - 2025-05-19
### Changed
- Update copyright and license to apache v2.0

## [2.8.2] - 2025-05-10
### Changed
- Enable FSD in test settings

## [2.8.1] - 2025-05-08
### Changed
- Moved main app loop frametime callback to preUpdate event for increased consistency

## [2.8.0] - 2025-04-28
### Changed
- GPU frametime collection is off by default, enabled by config in base_isaac_benchmark

## [2.7.0] - 2025-04-25
### Added
- Added callback for render thread when async rendering is enabled
- Added new field: Rendering FPS for async rendering cases

## [2.6.8] - 2025-04-09
### Changed
- Update all test args to be consistent

## [2.6.7] - 2025-04-04
### Changed
- Version bump to fix extension publishing issues

## [2.6.6] - 2025-03-26
### Changed
- Cleanup and standardize extension.toml, update code formatting for all code

## [2.6.5] - 2025-03-24
### Changed
- Migrate to Events 2.0

## [2.6.4] - 2025-03-11
### Changed
- Switch asset root for tests to internal nucleus

## [2.6.3] - 2025-01-26
### Changed
- Update test settings

## [2.6.2] - 2025-01-21
### Changed
- Update extension description and add extension specific test settings

## [2.6.1] - 2025-01-10
### Fixed
- Division-by-zero error when benchmarked script does not run app update

## [2.6.0] - 2025-01-06
### Changed
- Conditionally enable async benchmark if not running as standalone workflow

## [2.5.0] - 2025-01-02
### Removed
- Remove utils.SyncMode, utils.SampledScope

## [2.4.0] - 2024-11-26
### Added
- Added function to compute frametime metrics statistics using the middle 80% of data points

## [2.3.0] - 2024-11-26
### Added
- Added summary report generation for formatted KPI data

## [2.2.0] - 2024-11-15
### Changed
- Use subscription method to get physics simulation profiling data

## [2.1.0] - 2024-11-03
### Added
- Added OmniPerfKPIFile backend and made default option

## [2.0.3] - 2024-10-29
### Changed
- Updated dependencies and imports after renaming

## [2.0.2] - 2024-10-28
### Changed
- Remove test imports from runtime

## [2.0.1] - 2024-10-24
### Changed
- Updated dependencies and imports after renaming

## [2.0.0] - 2024-09-20
### Changed
- Extension renamed to isaacsim.benchmark.services

## [1.10.2] - 2024-09-09
### Fixed
- Physics time not captured unless app update was called

## [1.10.1] - 2024-09-05
### Fixed
- Convert sim_elapsed_time to ms for calculating real-time factor

## [1.10.0] - 2024-08-05
### Changed
- Use omni.physdx.get_physx_benchmarks_interface() to get physics simulation profiling data

## [1.9.0] - 2024-07-17
### Changed
- omni.hydra is not a required dependency, but is needed to collect memory stats
- omni.kit.test is a required dependency, not just for running tests

### Removed
- Removed unused omni.kit.profiler.window dependency

## [1.8.3] - 2024-07-15
### Added
- Ability to store custom measurements in a specified phase

## [1.8.2] - 2024-07-02
### Changed
- Use psutil to count CPU cores.

## [1.8.1] - 2024-06-25
### Removed
- Stray print statement in IsaacFrameTimeRecorder

## [1.8.0] - 2024-06-07
### Changed
- Always capture physics metrics even if stepping without rendering

## [1.7.0] - 2024-05-01
### Changed
- Removes dependency on isaacsim.core.nodes

## [1.6.0] - 2024-05-01
### Added
- Ability to enable/disable frametime and runtime separately when starting a phase

## [1.5.0] - 2024-04-29
### Changed
- Cleaned up imports
- Updated docstrings
- Removed unused functions

## [1.4.2] - 2024-04-15
### Fixed
- Error when zero frames were collected
- Test failure

## [1.4.1] - 2024-03-25
### Fixed
- Frametime collector skips frametime collection if start time is `None` (i.e if `set_phase(start_recording_time=False)` is called

## [1.4.0] - 2024-02-02
### Added
- User can now specify per-benchmark metadata when using BaseIsaacBenchmark, which will persist across phases

### Changed
- Refactors "middleware" in extension
- OsmoKPIFile backend now prints one KPI file per phase, rather than one KPI file per workflow
- Deprecates individual runtime/frametime APIs in BaseIsaacBenchmark, moves functionality to start_phase() and stop_collecting_measurements()
- metrics.measurements.TestRun renamed to metrics.measurements.TestPhase

## [1.3.2] - 2024-02-02
### Changed
- OSMOKPIFile writer logs exact KPI keys, rather than abbreviation.

## [1.3.1] - 2024-02-02
### Changed
- Updated path to the nucleus extension

## [1.3.0] - 2024-01-30
### Added
- IsaacStartupTimeRecorder measures startup time, collected only during "startup" phase

## [1.2.0] - 2024-01-25
### Added
- OsmoKPIFile writer logs KPIs to console.

## [1.1.0] - 2024-01-19
### Added
- Adds new BaseIsaacBenchmark for non-async benchmarking
- Adds new standalone examples for non-async benchmarking
- Adds OsmoKPIFile writer to publish KPIs compatible with OSMO's Kratos backend

### Fixed
- Async benchmark stability on new stage open
- ROS2 bridge camera helper

### Changed
- Move BaseIsaacBenchmark -> BaseIsaacBenchmarkAsync, for (eg) async unit tests

## [1.0.0] - 2024-01-04
### Changed
- Remove depdencies and added classes needed to make benchmarks work independently
- Helpers specific to certain benchmarks were moved to benchmarks extension

## [0.2.0] - 2023-12-14
### Added
- Added ROS2 camera graph helper

## [0.1.1] - 2023-11-30
### Changed
- Use get_assets_root_path_async()

## [0.1.0] - 2023-11-14
### Changed
- Moved utils from omni.isaac.benchmark into omni.isaac.benchmark.services

### Added
- Quasi-initial version
