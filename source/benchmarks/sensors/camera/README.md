<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Camera Benchmark

Measure camera rendering updates with optional physics stepping. The default workload uses a
synthetic obstacle scene and a sensor ring. Use `--scene` to supply an external scene.
The benchmark requires an RTX-capable GPU and the packages declared in `isaacsim.toml`.

## Workload

Defaults are one 1280×720 camera, 1,000 measured updates, a 1/60-second timestep, and CUDA image mapping.
Physics is disabled by default. Add `--step-physics` to initialize CPU PhysX and publish transforms
before each renderer step.

Use `--workload warehouse` for the comparison camera rig: cameras share position `[-8, 13, 2]`
and have evenly spaced viewing directions, with explicit lens, exposure, and rendering controls.
Without `--scene`, this mode loads `Isaac/Environments/Simple_Warehouse/full_warehouse.usd` from
`get_asset_root_path()`. Set `ISAACSIM_ASSET_ROOT` to select an asset collection or local mirror.
For the 6.3 comparison, select this workload, the same scene snapshot, `--step-physics`,
`--num-frames 600`, and `--readback none`.

By default, one warmup update precedes measurement. Its renderer request waits for initial loading and shader
compilation to finish. With `--step-physics`, setup first performs two physics initialization steps,
and the warmup update also advances physics. There are no extra paused rendering requests.

Use `--num-cameras` (alias `--num-sensors`), `--resolution`, `--num-frames`, and
`--gpus` to configure a run. `--warmup-frames N` selects any positive count (default: `1`). Increase it when initial updates show startup transients.
`--readback cpu` selects CPU image mapping; `--readback none` skips mapping. Changing `--render-vars`, `--time-step`, or other workload options requires matching settings
in the comparison run. `--print-stage` prints the composed overlay without starting simulation;
`--export-stage` saves it and continues the run. Run `--help` for all options.

## Native OVSensors

Use `--driver ovsensors` to step the native OVSensors OVRTX provider and retrieve its outputs without
simulation-participant scheduling or output publication. `--readback` defaults to `cpu`; `none`
skips tensor mapping, and `cuda` is rejected. Renderer settings and optional CPU physics match the
direct OVRTX path. For commands and the execution-path table, see
{ref}`Run a benchmark <isaacsim-libraries-benchmarking-run>`.

## Sensor participant

`--driver sensor-participant` renders the cameras as an application does. The benchmark steps a
simulation in which an `isaacsim.sensors.participant` renders them through the rendered provider and
publishes each RenderVar's output to the stage, then reads every output frame back after each
update. `--renderer` selects `full.rtx` (the default), `lite.gl` or `lite.vk`; the lite renderers produce only
`LdrColor` and `DistanceToImagePlaneSD`. Each camera renders at the update rate, and validation
requires one new valid frame from every RenderVar in each update. With `--step-physics`, a physics
participant steps before the cameras in each update. The `lite.vk` renderer requires the optional
`isaacsim-rendering-lite-vk` library and a Vulkan 1.3 driver.

The participant creates its renderer with default settings and publishes outputs in host memory, so
`--gpus`, `--renderer-profiling` and `--readback cuda` are rejected, `--readback` defaults to `cpu`, and
no renderer log is written. Each update includes the participant's copy of every output to the stage.
`--readback none` reads only each frame's validity and identity. Compare results only with the same
driver and renderer. Participant results record both in their parameters and workload audit; direct and OVSensors
results record their driver.

## Results and comparison

`--output` selects the benchmark JSON. Its default is `isaacsim-benchmarks/camera_result.json` under
the system temporary directory; `ISAACSIM_BENCHMARK_OUTPUT_DIR` overrides that directory.
`renderer-settings.json` and `camera_workload.json` are written beside it. The direct driver also
writes `camera_ovrtx.log` there.
Use a separate output directory for each run.

`update_start_interval_ms` measures consecutive update starts and retains 599 intervals for 600
measured updates. The first start establishes the baseline. The standard `duration_ms` metric
separately retains all 600 workflow call durations. Start intervals also include the runner's resource
snapshots and bookkeeping outside the workflow stopwatch, even without `--capture-collector`.
For workload throughput, compute `1000 / metrics.duration_ms.statistics.mean` per run, then report the
median across repeated runs. `throughput_per_s.statistics.mean` averages individual update rates and
is not overall throughput. Use `1000 / mean(update_start_interval_ms)` only for throughput including
harness work, and keep that timing boundary explicit in comparisons.

Named regions report physics stepping, transform
publication when enabled, rendering, and optional readback. These CPU wall-clock measurements include workflow
overhead. They do not isolate GPU
execution or internal physics-engine execution.

The result parameters and workload audit record `step_physics` to distinguish the two workloads.
The audit records physics state at measurement start, total steps, produced camera frames,
and timing intervals. Validation requires every camera to produce its requested outputs on each
update. CPU readback additionally checks that measured images contain nonzero values.

Runtime versions and integrations can differ in scheduling overhead, readiness implementations, and
renderer or physics behavior. Matching settings does not prove pixel or collider equivalence.
Compare the same asset snapshot, GPU selection, driver, and cache conditions, and inspect the
workload audits before interpreting performance differences.

## Test

`test.py` checks the warehouse option, camera configuration, short-run metrics, and physics counts.
A local falling-cube fixture verifies that rendering-only mode leaves the cube fixed and that enabling
physics publishes motion into the shared rendering stage and changes the image. The tests do not download the warehouse.
