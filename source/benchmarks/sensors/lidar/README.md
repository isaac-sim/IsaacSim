<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# RTX Lidar Benchmark

The `LidarSensor` factory creates a WPM or Core sensor batch.

The default workload uses a synthetic obstacle scene and sensor ring, with WPM sensors and CUDA
point-cloud mapping. Use `--workload warehouse` for sensors at `[-8, 13 + 2*i, 2]` with a shared
beam orientation. This mode loads `Isaac/Environments/Simple_Warehouse/full_warehouse.usd` from
`get_asset_root_path()` unless `--scene` supplies another scene. Set `ISAACSIM_ASSET_ROOT` for an
asset collection or local mirror. Composition preserves source stage metadata, including units and up axis.
`--synthetic-scene` remains an alias for selecting the synthetic workload and cannot accompany `--scene`.

Select the sensor model with `--lidar-model wpm` (default) or `--lidar-model core`.
Core loads `Isaac/Sensors/NVIDIA/Example_Rotary.usda` under the configured asset root.
Use `--lidar-model core --lidar-type Solid_State` for the solid-state example, or `--core-config PATH_OR_URL`
to provide a self-contained USD configuration with Core attributes on its default prim.
The result parameters record the selected model, Core scan type, and configuration path.
Core configurations remain USD references so OVStage resolves native URLs, references, and variants during setup.
Remote warehouse units, axis, default prim, and timeline metadata are also read through OVStage.

Matching the warehouse and sensor configuration does not establish equivalent measured work.
By default this benchmark measures rendering and optional readback. Add `--step-physics` to initialize
OvPhysX, advance two initialization steps, and step physics and publish transforms before every render update.
Application event-loop and graph work differ between runtimes. In current 6.3, viewport updates
are disabled for the default headless run and debug drawing is opt-in.

## Scan cadence

A lidar sweeps over time. By default, it supplies a point cloud only after a scan completes. Two
defaults for the WPM model override that behavior to make each step a fixed unit of work. Instant
lidar makes every emission a full scan. Partial outputs make the sensor emit on every step instead
of only at scan boundaries.

Core defaults to accumulated scans, with instant mode and partial outputs disabled. Use
`--instant-lidar` / `--no-instant-lidar` and `--partial-outputs` / `--no-partial-outputs` to set
either behavior explicitly for either model.

`--frame-rate` defaults to the Wpm schema's 10 Hz. Runs that produce no returns fail validation
instead of saving a profile of empty work.

## Options

Defaults are one lidar at 10 Hz, one initial readiness request, and 1,000 measured updates read back
on CUDA. For CPU readback, use `--readback cpu`. To render without output mapping, use
`--readback none`. With `none`, validation makes sure that the sensors produce frames. It does not
examine their contents.

Warmup defaults to one renderer update.
`--warmup-frames N` selects any positive count (default: `1`). Increase it when initial updates show startup transients.

Motion BVH defaults to enabled. The stationary 6.3 comparison explicitly uses `--motion-bvh disable`.

Coordinates default to `CARTESIAN`. Use `--coords-type SPHERICAL` for the 6.3 comparison.

For the 6.3 comparison, use `--workload warehouse --lidar-model core --step-physics
--readback none --coords-type SPHERICAL --motion-bvh disable --resolution 1 1`,
the same warehouse and Core sensor snapshot, and `--num-frames 599`. Leave `--capture-collector` off;
the runner still takes resource snapshots.

The render product defaults to 640×480. Use `--resolution WIDTH HEIGHT` to override it.
These dimensions do not specify the number of LiDAR points; the sensor scan configuration determines that.

Use `--help` for the full command line, including `--coords-type`, `--frame-of-reference`,
`--include-invalid-points`, `--motion-bvh`, `--readback`, and `--scene`.

Direct execution runs the benchmark once and reuses existing caches.

## Native OVSensors

Use `--driver ovsensors` to step the native OVSensors OVRTX provider and retrieve its outputs without
simulation-participant scheduling or output publication. `--readback` defaults to `cpu`; `none`
skips tensor mapping, and `cuda` is rejected. Renderer settings and optional CPU physics match the
direct OVRTX path. For commands and the execution-path table, see
{ref}`Run a benchmark <isaacsim-libraries-benchmarking-run>`.

## Sensor participant

`--driver sensor-participant` renders the lidars through an `isaacsim.sensors.participant` in a
simulation, as an application does, and reads each `PointCloud` back after each update. Only OVRTX
renders lidars. A lidar publishes when it completes a scan, so updates without a new scan publish
nothing, and validation requires at least one valid scan from each lidar. `--motion-bvh` applies to direct and OVSensors runs. With `--step-physics`, a physics participant steps before the lidars in each update.

The participant creates its renderer with default settings and publishes outputs in host memory, so
`--gpus`, `--renderer-profiling` and `--readback cuda` are rejected, `--readback` defaults to `cpu`, and
no renderer log is written. Each update includes the participant's copy of every output to the stage.
`--readback none` reads only each frame's validity and identity. Compare results only with the same
driver and renderer. Participant results record both in their parameters and workload audit; direct and OVSensors
results record their driver.

## Results

A run writes its measured frame times and configuration to the JSON file selected by `--output`. The
default is `isaacsim-benchmarks/lidar_result.json` under the system temporary directory.
`ISAACSIM_BENCHMARK_OUTPUT_DIR` overrides this default directory. The direct driver writes its renderer log,
`lidar_ovrtx.log`, next to the result.

For workload throughput, use `1000 / metrics.duration_ms.statistics.mean` for each run, then report
the median across repeated runs. Do not use `throughput_per_s.statistics.mean`: it averages per-update
rates, which overstates overall throughput when scan-completing updates take longer than other updates.

`duration_ms` measures the workflow call. `update_start_interval_ms` also includes time between
calls, including the runner's resource snapshots and bookkeeping even without `--capture-collector`.
599 updates yield 599 workflow durations and 598 start intervals. To report throughput including
that harness work, use `1000 / mean(update_start_interval_ms)` and label the measurement accordingly.
The 6.3 application intervals include different application and graph work, so matching the interval
count alone does not establish equivalent timing boundaries or an isolated renderer speedup.
`<name>_workload.json` records update counts and physics progress. These are CPU wall-clock
measurements, not isolated GPU execution times.

Use the examples launcher’s Nsight Systems profiling command to capture measured frames with
`--scope benchmark` on Linux x86_64. Use `--scope full` for the entire process, Windows, or Linux
aarch64. The generated example catalog gives launcher commands. The profiling command’s `--help`
describes report output options.

`--print-stage` prints the composed USDA and exits without a renderer. `--export-stage` writes the
same layer to `lidar_stage.usda` beside the result, or to the supplied path, and continues the run.

## Requirements

The benchmark declares `isaacsim_performance` for measurement and results. It declares
`isaacsim_client` and `isaacsim_usd` for render-prim authoring. `RenderProduct` wraps the
renderer-specific product definitions and connects each sensor to its ordered `RenderVar` outputs.
`isaacsim.toml` declares `ovrtx`, `ovstage`, NumPy, and Warp.

To do a measured run, you must have a GPU with an operational RTX driver stack. A GPU is not
necessary for `--print-stage`. Because the manifest declares this `gpu` requirement, the example
runner reports this benchmark's test as skipped on a machine without a GPU. It does not report a
failure.

## Test

`test.py` runs a short benchmark with CPU readback through this same command line. It examines the
composed stage, run validity, recorded configuration, and measured frames.
The smoke run uses `--synthetic-scene`; local fixtures check warehouse selection and scene metadata.

The benchmark uses `isaacsim.client.prims.sensors.rendered` to create sensor configuration and output
prims. The benchmark controls the OVRTX renderer, frame scheduling, and output readback.

The sensor factory creates and validates the selected `outputs` and `output_channels`. It connects
their RenderVars to each product. The benchmark configures the products through their wrappers.
