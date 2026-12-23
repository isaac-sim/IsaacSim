<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture scene variants while paused

Capture color variants at paused points in the cube's fall, including its initial pose, a midair pose, and
first contact with the floor. The initial batch starts before the first physics step. Each later batch starts
after a blocking simulation step.

After the simulation starts, writes to its live stage are queued as simulation input. They become visible after the
next simulation step. The example uses a separate render stage so color edits are visible while physics stays paused.
At each checkpoint, it copies the cube's pose to the render stage and changes only the render stage's color.
It clears temporal render history and renders each variant with a zero-duration OVRTX step. The simulation stage
keeps its original appearance and physics state throughout the batch.

`captures.jsonl` records the checkpoint, simulation time in seconds (`simulation_time_s`), pose, velocity, color,
and measured contact force where available. All images in a batch share a simulation time. The separate renderer clock
stays at zero. The contact force at the first contact step includes the landing impact, so it is much larger than
the cube's weight.

## Options

Use `--output` to set an empty directory for the PNGs and capture metadata. By default, the example uses a new
temporary directory.

Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
