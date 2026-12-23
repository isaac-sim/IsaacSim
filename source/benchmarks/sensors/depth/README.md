<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Single-View Depth Sensor Benchmark

Measure how much time `ovrtx` takes per frame to run a ring of simulated stereo depth sensors.
The benchmark places `--num-sensors` cameras around a scene with a ground plane, lights, and
obstacles. It applies `OmniSensorGenericDepthSensorSingleViewAPI` to each camera. At each frame,
it maps the requested outputs to the device you select with `--readback`. Use `--readback none`
to skip this step.

Depth configuration belongs to the camera model. Its render product requests the render variables
that depth processing uses and the selected depth outputs.

The sensor benchmarks use the same default scene, common command-line options, and
`isaacsim.performance.benchmarking` result format. To compare frame times, include the effects of
each sensor's scan cadence, outputs, resolution, and readback mode.

## Reading a multi-sensor run

For rendering, you must have an OVRTX release that supports
`OmniSensorGenericDepthSensorSingleViewAPI`.
During readback, `unwritten_outputs` counts requested output buffers that map with fewer than
two dimensions. The benchmark does not read back post-process input variables or include them in
this count. Use this counter to check output availability when you increase `--num-sensors`.

## Options

Warmup is fixed to one renderer update, which completes initial loading and shader compilation.
`--warmup-frames` accepts only `1` for runner compatibility.

Defaults are one sensor at 1280x720, one initial readiness request, and 1,000 measured frames read
back on CUDA. For CPU readback, use `--readback cpu`. To render without output mapping, use
`--readback none`. With `none`, validation makes sure that the sensors produce frames. It does not
examine their contents.

`--render-vars` selects the depth-sensor outputs, from `DepthSensorDistance`, `DepthSensorImager`,
`DepthSensorPointCloudPosition`, and `DepthSensorPointCloudColor`. Use `--help` for the full command
line, including the simulated `--baseline-mm`, `--focal-length-pixel`, `--max-disparity-pixel`, and
`--confidence-threshold`.

Direct execution runs the benchmark once and reuses existing caches.

## Sensor participant

`--driver sensor-participant` renders the depth sensors through an `isaacsim.sensors.participant` in a
simulation, as an application does, and reads the selected outputs back after each update. Only OVRTX
renders depth sensors. Each sensor renders at the update rate, and validation requires one new valid
frame from every selected output in each update.

The participant creates its renderer with default settings and publishes outputs in host memory, so
`--gpus`, `--renderer-profiling` and `--readback cuda` are rejected, `--readback` defaults to `cpu`, and
no renderer log is written. Each update includes the participant's copy of every output to the stage.
`--readback none` reads only each frame's validity and identity. Compare results only with the same
driver and renderer. Participant results record both in their parameters and workload audit; direct
results have neither parameter.

## Results

A run writes its measured frame times and configuration to the JSON file selected by `--output`. The
default is `isaacsim-benchmarks/depth_result.json` under the system temporary directory.
`ISAACSIM_BENCHMARK_OUTPUT_DIR` overrides this default directory. The direct driver writes its renderer log,
`depth_ovrtx.log`, next to the result.

Use the examples launcher’s Nsight Systems profiling command to capture measured frames with
`--scope benchmark` on Linux x86_64. Use `--scope full` for the entire process, Windows, or Linux
aarch64. The generated example catalog gives launcher commands. The profiling command’s `--help`
describes report output options.

`--print-stage` prints the composed USDA and exits without a renderer. `--export-stage` writes the
same layer to `depth_stage.usda` beside the result, or to the supplied path, and continues the run.

CUDA readback makes sure that the renderer produces frames and can map outputs. It does not examine
pixel values. CPU readback also rejects runs with only unresolved depth samples.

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

The benchmark passes `--render-vars` to `DepthCameraSensor.define(outputs=...)`. This method
validates the selection and connects the requested RenderVars to each product. It adds depth input
variables automatically.

The draft schema package defines depth parameters on camera prims under `omni:sensor:depthSensor:*`.
For rendering, a matching OVRTX release is necessary. The 0.6 renderer pinned on develop does not
support this schema contract.
