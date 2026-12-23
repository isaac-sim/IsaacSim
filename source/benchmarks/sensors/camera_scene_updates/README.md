<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Camera Scene Update Benchmark

Measure the cost of rendering one camera as physics moves bodies at each step. The benchmark
records how the renderer updates the scene. Choose the sensor or renderer participant and
use OpenGL, Vulkan, or OVRTX.

A renderer that learns which prims changed since its last frame updates only those. One that does not
reads the whole scene each frame, so its cost grows with the scene rather than with what moved. This
benchmark separates the two: moving bodies stay fixed while `--static-prims` grows the scene.

## Workload

Physics steps `--bodies` rigid bodies at `--physics-rate` (default 60 Hz). Gravity, angular damping and
sleeping are off and every body spins in place, so physics writes every body pose at every step and no
body comes to rest.
`--body-visuals child` (the default) gives each body a child cube, as robot links carry their meshes.
`--body-visuals self` makes each body a cube. `--static-prims` adds cubes that physics never moves.

The camera renders one 640×480 `LdrColor` image every `--camera-divisor` physics steps (default 2, 30 Hz).
`--camera-path` selects the participant that renders it:

- `sensor-participant`: `isaacsim.sensors.participant` with the rendered provider of `--renderer`.
- `renderer-participant`: `isaacsim.rendering.manager` with `--renderer`, publishing host pixels.
- `none`: no camera, which measures physics alone.

## What one sample measures

One sample advances the simulation by one camera period. `between_frames` measures the physics steps
before the camera's time, and `frame_update` measures the camera's time: one physics step, then the
camera. Subtract `frame_update` of a `--camera-path none` run to get the camera's cost. Validation
checks that physics moved every body in each period, that each period ends with a new valid camera
frame rendered at the period's time, and, through the sensor participant, that the camera published
exactly one frame in the period.

## Scene update decisions

`--scene-update-log` records the scene update that OpenGL or Vulkan chose for each frame. The run sets
`OVR_PROFILE_NATIVE_PHASES=1` and `ISAACSIM_LITE_GL_PROFILE=1` and writes the process's standard error to
`<output>_scene_updates.log`. `<output>_scene_updates.json` counts the decisions of the measured frames;
`measurement_marker_found` is false when the counts include warmup:

- `modes`: `full` reads the whole scene; `delta`, `transform` and `unchanged` read only what changed.
- `journal_applied`: frames that took the physics transform journal.
- `journal_refusals`: why the renderer could not use the journal, such as a residual proof it could not make.

OVRTX prints no such decisions. The diagnostics slow every frame, so compare timings only between runs
without `--scene-update-log`.

## Comparisons

Run each option separately for both camera paths, keeping the other settings the same.
The `--renderer lite.vk` option requires the optional `isaacsim-rendering-lite-vk` library and a
Vulkan 1.3 driver.

| Question | Vary |
|---|---|
| Does the camera's cost follow the scene or the motion? | `--static-prims 0`, `--static-prims 2000`, `--static-prims 20000` |
| Does a camera slower than physics lose the incremental path? | `--camera-divisor 1`, `--camera-divisor 2`, `--camera-divisor 4`, `--camera-divisor 8` |
| Do child meshes below bodies force a full read? | `--body-visuals child`, `--body-visuals self` |
| Which renderers are affected? | `--renderer lite.gl`, `--renderer lite.vk`, `--renderer full.rtx` |

Other options are `--resolution`, `--warmup-frames` (default 10), `--measured-frames` (default 120),
`--output` and `--capture-collector`. The result is written to `camera_scene_updates.json` under
`ISAACSIM_BENCHMARK_OUTPUT_DIR`, or under `isaacsim-benchmarks` in the system temporary directory.
