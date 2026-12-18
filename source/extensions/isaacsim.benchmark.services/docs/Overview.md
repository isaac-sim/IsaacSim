# Overview

isaacsim.benchmark.services provides a comprehensive framework for performance benchmarking in Isaac Sim applications. The extension offers structured approaches to measure and analyze CPU, GPU, memory, and frame time performance through both synchronous and asynchronous benchmark implementations.

## Key Components

### {class}`BaseIsaacBenchmark <isaacsim.benchmark.services.BaseIsaacBenchmark>`

The synchronous benchmark class designed for standalone scripts that need deterministic performance measurements. It provides phase-based benchmarking where different stages of execution can be measured independently.

```python
benchmark = BaseIsaacBenchmark(benchmark_name="MyBenchmark", workflow_metadata={"metadata": []})
benchmark.set_phase("loading")
# load stage, configure sim, etc.
benchmark.store_measurements()
benchmark.set_phase("benchmark")
# run benchmark
benchmark.store_measurements()
benchmark.stop()
```

### {class}`BaseIsaacBenchmarkAsync <isaacsim.benchmark.services.BaseIsaacBenchmarkAsync>`

An asynchronous benchmark class that inherits from `**omni.kit.test.AsyncTestCase**`, enabling integration with Isaac Sim's test framework. This approach is ideal for test cases that require async operations and proper test lifecycle management.

```python
class MyBenchmark(BaseIsaacBenchmarkAsync):
    async def setUp(self):
        await super().setUp()

    async def test_my_benchmark(self):
        self.set_phase("loading")
        await self.fully_load_stage("path/to/stage.usd")
        await self.store_measurements()

        self.set_phase("benchmark")
        # ... run benchmark ...
        await self.store_measurements()

    async def tearDown(self):
        await super().tearDown()
```

## ROS 2 Benchmark Environment

For benchmark scripts that enable ROS 2 Bridge functionality, use the standard Isaac Sim launchers so the bundled ROS 2 runtime is configured automatically when `ROS_DISTRO` is unset. On Linux, the launcher selects Jazzy on Ubuntu 24.04 and Lyrical on Ubuntu 26.04. If the benchmark depends on custom ROS 2 message packages, a robot workspace, `package://` resources, a custom RMW implementation, or a non-default ROS 2 distribution, source that ROS 2 environment before launching Isaac Sim.

## Functionality

### Phase-Based Measurement

Both benchmark classes organize measurements into distinct phases, allowing developers to isolate performance characteristics of different execution stages. Each phase can selectively enable frame time and runtime recording based on measurement requirements.

### Data Collection

The framework includes multiple data recorders that capture various performance metrics:
- **app_frametime**: Application frame timing measurements
- **cpu_continuous**: Continuous CPU utilization monitoring  
- **gpu_frametime**: GPU frame rendering measurements
- **hardware**: Hardware specifications and capabilities
- **memory**: Memory usage tracking
- **physics_frametime**: Physics simulation timing
- **render_frametime**: Rendering pipeline measurements
- **runtime**: Overall execution time tracking

### Stage Loading and the Fixed-Step Start

`fully_load_stage` opens a stage and waits, with a bound, until USD loading reports idle. After the final setup of
cameras, sensors, graphs, controllers, and GPU assignments, call `finish_loading` with the explicit list of expected
render products; an empty list declares a workload that renders nothing. `finish_loading` gives every machine the same
measurement start (physics step count, simulation time, and body state):

1. Physics is initialized without playback (`fixed_step_start.initialize_simulation`).
2. With the timeline paused, USD loading and renderer streaming drain and every camera product delivers a fresh
   frame. Products that render only as simulation time advances (RTX lidar and radar, tick-rate cameras) render
   nothing while paused; when they are the whole set, or include a tick-rate camera, renderer streaming drains at the
   boundary instead (step 4). Readiness also waits for the RTX renderer, which initializes asynchronously, to attach and for the
   material library to finish its MDL cache, even when no product is declared. That wait is bounded by 120 s or half
   the readiness timeout, then readiness continues with a warning.
   Hardware-dependent waiting happens only here; if physics steps, the run fails.
   Readiness first hides the viewport overlays that RTX draws into every render product (grid, selection outline,
   light and camera gizmos, physics colliders), as Replicator does for a capture, so render products show only scene
   content
   (`loading.VIEWPORT_OVERLAY_SETTINGS`; the loading audit's `viewport_overlays` records the values before and after).
3. The timeline plays for exactly the profile's `warmup_updates` app updates.
4. USD loading during the warmup fails the run. Renderer streaming is recorded; if it is still busy at the boundary,
   the timeline pauses and render-only updates run, with physics held, until streaming is idle (bounded by the
   readiness timeout), then playback resumes without an extra physics step. When no declared product renders while
   paused, nothing renders during that drain, so it waits at most 10 s for asynchronous loaders and then records the
   boundary as unsettled (`unsettled_without_paused_render`) with a warning instead of failing.
5. At the measurement start, the step count, simulation time, and time-driven sensor output (RTX lidar and radar,
   cameras with a tick rate) are verified, never waited for, and rendering must be synchronous with the
   fixed-timestep run loop (`/app/runLoops/main/manualModeEnabled=true`). Any mismatch fails the run.
6. The loading phase stops, its audit is written, and the measurement phase starts immediately.

Benchmarks run with the base Python app (`SimulationApp`); async rendering during playback is unsupported.
`data/benchmark_profiles.json` declares each benchmark's `start_mode` and `warmup_updates`: 20 updates by default,
60 for manipulation vision, 0 for Cosmos and SDG physics randomization (their settling is the measured workload), and
`explicit_stepping` with 0 updates for MobilityGen, which steps physics itself and never plays the timeline.

```python
from isaacsim.benchmark.services.fixed_step_start import initialize_simulation

benchmark.set_phase("loading", start_recording_frametime=False)
benchmark.fully_load_stage(scene_url)
initialize_simulation()  # Physics views without playback.
# Create sensors and graphs; set initial poses and controller state.
benchmark.finish_loading(expected_render_product_paths, before_benchmark=start_commands)
# Run every measured update.
```

- Do not play the timeline (`isaacsim.core.experimental.utils.app.play()`) before `finish_loading`. Graphs that
  create render products on playback ticks use `play_fixed_updates` for an exact number of updates, which pauses
  afterwards.
- Start drives and controllers in `before_benchmark`, which may only queue commands: an app update or clock change in it
  fails the run. `workload_setup.prime_twist_command` queues a ROS command there so the first measured tick consumes it.
- Errors logged during loading fail `finish_loading`, and a failed loading phase is never published.
- Each boundary writes `loading_<audit-id>.json` (schema 3) to the metrics folder with the readiness record and the
  `start_state` record.

Earlier versions started measuring after a short, unverified warmup, or none. Loading now also includes paused
readiness and the fixed, verified warmup, so benchmark-phase frame times exclude cold first frames and loading times
grow. Results before and after this start are not comparable.

### Validation After Measurement

`validation_report.finish_validation(benchmark, configuration, collect)` checks that a benchmark did its work without
touching the measured timing. `begin_validation` stores the measured phase first; the `collect` callback then reads
the retained end state, `benchmark.stop()` writes the metrics, and the run fails if validation did not pass.

```python
from isaacsim.benchmark.services.validation_capture import CaptureSession, capture_images
from isaacsim.benchmark.services.validation_report import finish_validation


def collect(report):
    with CaptureSession(report) as session:  # pauses; any capture that advances the simulation raises
        capture_images(report, session, products, rgb=True, segmentation=True)


finish_validation(benchmark, {"num_frames": n_frames, "products": products}, collect)
```

- `validation_capture` reads final robot poses (`collect_robot_endpoints`, `collect_articulation_endpoints`), PhysX
  raycasts, camera RGB, depth, and instance coverage, and RTX lidar and radar scans. Lidar and radar use coarse
  statistics of the last scan each sensor completes with time held at the measurement end (paused updates settle
  it, so every machine records the same scan whatever its pipeline latency).
- Each run writes `<benchmark>/<run-id>/validation.json` and its artifacts under `ISAAC_BENCHMARK_VALIDATION_OUTPUT`.
  Only the statuses are KPIs (phase `validation`): `validation_execution_status`, `reference_status`,
  `correctness_status`, `performance_valid`, and `canonical_configuration`.

#### References

The expected end states ship with the benchmarks, in `standalone_examples/benchmarks/references/<benchmark>/<variant>/`:
`reference.json` lists each expected value (poses, joint states, sensor statistics, work and dataset counts, visible
instances) with its limit, and the golden images of scene_loading and camera sit beside it. Validation finds them next
to the running script, in the source tree and in packaged builds. One reference serves every machine: the GPU model
and count are never part of it; the one exception is the declared render-sharing split below.

- **Canonical variants.** Each profile in `data/benchmark_profiles.json` names its `variants`, the argument sets its CI
  tests run (`default` when there is one). A run whose arguments equal a variant's (runner flags such as `--no-window`
  and Kit `--/` settings aside) is compared with that variant's reference. A run that validates several cases (the
  evobot populations) declares them as `reference_parts` and has one reference per case, such as `population_1`. A missing reference or a value outside its
  limit fails.
- **Custom configurations.** Other arguments run every execution check and report `reference_status` -1
  ("configuration not referenced") without failing.
- **Camera golden images.** benchmark_camera scales to many cameras on up to 8 GPUs, so only camera 0 (whose pose
  does not depend on the camera count) has a golden image and instance coverage; the other cameras are checked for
  a delivered, non-empty frame of the expected layout (`capture_images(..., reference_products=[0])`).
- **Declared render-sharing split.** References are the same on every GPU model and count, and the update tool refuses
  outputs that depend on the GPU count, with one documented exception: a profile's `render_sharing_split` gives a
  variant separate `alone` and `shared` references (named like parts: `alone` for the `default` variant,
  `<variant>_alone` otherwise), and the profile and each reference file state why (`note`). The run decides from the
  per-product device masks in its loading audit: the first render product (camera 0) is `shared` when another of the
  benchmark's products is assigned to its GPU, `alone` otherwise; `validation.json` records the masks and the decision
  (`details.render_sharing`), and an unknown assignment fails (`render_sharing_determined`). benchmark_camera uses it
  because the RTX Real-Time 2.0 radiance cache gives a render product darker indirect light when another product
  renders on the same GPU: in CI the one-GPU job is `shared` and the two-GPU job `alone`. Measured with 1 to 3
  co-resident products; the effect is binary (any other active product on the same GPU). The tool still refuses GPU-count
  differences within each part. Only the render products the benchmark declares count; an undeclared product such
  as a viewport is not seen. Remove the split once the RTX issue is fixed; the profile reason and the reference notes
  must stay equal.
- **Versioning.** References are versioned with the scripts; to change them, regenerate and commit. The references in
  a checkout are the references for that checkout's benchmarks, the merge request review that commits them is their
  approval, and `git log` is their history.

#### Updating benchmark references

When a change alters a benchmark's results on purpose, its comparison fails with "Results differ from the shipped
reference". Regenerate the references and commit them with the change:

1. Run the benchmark jobs (or, for a quick local update, the benchmark at least three times with
   `ISAAC_BENCHMARK_VALIDATION_OUTPUT` set). CI runs on several hosts show the spread between machines; local runs
   do not.
2. Regenerate:

   ```bash
   python3 tools/isaac/update_benchmark_references.py --pipeline <pipeline-id> [<pipeline-id> ...] [--benchmark <name>]
   python3 tools/isaac/update_benchmark_references.py --from-artifacts <run directories> [--benchmark <name>]
   ```

   `--pipeline` downloads the artifacts of the pipeline's finished benchmark jobs with an authenticated `glab`
   (failed jobs included; reports whose validation did not execute are skipped), and `--exclude-job <id>` drops a
   job. Reports without a recorded variant (custom configurations) are skipped. Each variant needs at least three
   canonical runs. The tool takes the median as the expected value (the
   medoid image as the golden image), sets each limit to three times the largest residual between runs and never
   below a per-metric floor, and refuses to write outputs that depend on the GPU count. It rewrites the files in
   place, prints what changed and which runs it used, and leaves unchanged references untouched; `--dry-run` only
   prints. It also refuses a reference that no longer covers one of the profile's `validation_checks`.
3. Review the change as a normal diff (the `validation-diff-gifs` skill shows image changes), list the source runs in
   the commit message, and commit golden images through Git LFS.

### Custom Measurements

The framework supports storing custom measurement data alongside the standard metrics, enabling domain-specific performance analysis through the `store_custom_measurement` method.

Supported custom measurement types depend on the selected metrics backend. `JSONFileMetrics` preserves
`SingleMeasurement`, `BooleanMeasurement`, `DictMeasurement`, and `ListMeasurement` values. `OmniPerfKPIFile`
writes only scalar `SingleMeasurement` values; passing another measurement type logs a warning and omits that value
from the KPI output.

## Configuration

The extension provides settings for customizing benchmark behavior:

- `metrics.nvdataflow_default_test_suite_name`: Sets the default test suite identifier for organized metric collection
- `metrics.metrics_output_folder`: Specifies the directory for metric output files  
- `metrics.randomize_filename_prefix`: Controls whether output filenames include random prefixes to distinguish multiple benchmark runs

## Dependencies

The extension integrates with Isaac Sim's core systems through several dependencies. It uses `**omni.kit.test**` to provide the async test case foundation for {class}`BaseIsaacBenchmarkAsync <isaacsim.benchmark.services.BaseIsaacBenchmarkAsync>`, and leverages `**omni.physics**` and `**omni.physics.physx**` for physics-related performance measurements.
