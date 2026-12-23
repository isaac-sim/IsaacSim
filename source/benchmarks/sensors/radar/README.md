<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# RTX Radar Benchmark

Measure how much time `ovrtx` takes per frame to run a ring of RTX radars. The benchmark places
`--num-sensors` `OmniRadar` prims around a scene with a ground plane, lights, and obstacles.
It updates their `PointCloud` render products for `--num-frames` frames. At each frame, it maps
the detections to the device you select with `--readback`. Use `--readback none` to skip this step.

The sensor benchmarks use the same default scene, common command-line options, and
`isaacsim.performance.benchmarking` result format. To compare frame times, include the effects of
each sensor's scan cadence, outputs, resolution, and readback mode.

## Scan cadence

Because a radar emits detections at its own scan rate, a step produces a frame only when a scan
completes. The default rate is 10 Hz, the specified rate of the generic WPM DMAT model. With the
default 1/60 s step, this gives one frame every six steps. To include a complete scan, keep
`--num-frames` well above six.

A higher `--frame-rate` breaks the model's scan pattern. The sensor continues to emit frames, but
they have no detections. As a result, the run fails instead of saving a profile of empty work.

## Options

Warmup is fixed to one renderer update, which completes initial loading and shader compilation.
`--warmup-frames` accepts only `1` for runner compatibility.

Defaults are one radar at 10 Hz, one initial readiness request, and 1,000 measured frames read back
on CUDA. For CPU readback, use `--readback cpu`. To render without output mapping, use
`--readback none`. With `none`, validation makes sure that the sensors produce frames. It does not
examine their contents.

Use `--help` for the full command line, including `--coords-type`, `--frame-of-reference`,
`--motion-bvh`, `--readback`, and `--scene`.

Direct execution runs the benchmark once and reuses existing caches.

## Sensor participant

`--driver sensor-participant` renders the radars through an `isaacsim.sensors.participant` in a
simulation, as an application does, and reads each `PointCloud` back after each update. Only OVRTX
renders radars. A radar publishes when it completes a scan, so updates without a new scan publish
nothing, and validation requires at least one valid scan from each radar. `--motion-bvh` applies only
to direct runs.

The participant creates its renderer with default settings and publishes outputs in host memory, so
`--gpus`, `--renderer-profiling` and `--readback cuda` are rejected, `--readback` defaults to `cpu`, and
no renderer log is written. Each update includes the participant's copy of every output to the stage.
`--readback none` reads only each frame's validity and identity. Compare results only with the same
driver and renderer. Participant results record both in their parameters and workload audit; direct
results have neither parameter.

## Results

A run writes its measured frame times and configuration to the JSON file selected by `--output`. The
default is `isaacsim-benchmarks/radar_result.json` under the system temporary directory.
`ISAACSIM_BENCHMARK_OUTPUT_DIR` overrides this default directory. The direct driver writes its renderer log,
`radar_ovrtx.log`, next to the result.

Use the examples launcher’s Nsight Systems profiling command to capture measured frames with
`--scope benchmark` on Linux x86_64. Use `--scope full` for the entire process, Windows, or Linux
aarch64. The generated example catalog gives launcher commands. The profiling command’s `--help`
describes report output options.

`--print-stage` prints the composed USDA and exits without a renderer. `--export-stage` writes the
same layer to `radar_stage.usda` beside the result, or to the supplied path, and continues the run.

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

The benchmark uses `isaacsim.client.prims.sensors.rendered` to create sensor configuration and output
prims. The benchmark controls the OVRTX renderer, frame scheduling, and output readback.

The sensor factory creates and validates the selected `outputs` and `output_channels`. It connects
their RenderVars to each product. The benchmark configures the products through their wrappers.
