<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture without simulation

Save the authored scene as frame `0000`. Then change the cube's color and move its center within a one-meter square
in the XY plane. Save one RGB image after each edit.

The example renders the committed stage directly with OVRTX and writes PNGs with ovannotators. It starts no
simulation and does not play USD animation. The `captures.jsonl` file records time `0.0` for every capture, along
with the stage revision and the cube's position and color. The example uses a zero-duration OVRTX step with a plain
camera that renders on each step, so the renderer clock also stays at zero. The example clears the render history
before each capture so the previous cube pose does not affect the next image.

## Options

Use `--output` to set an empty output directory. By default, the example uses a new temporary directory.

Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.

Use `--num-variants` to set the number of randomized captures after frame `0000`, or set it to `0` to save only the
initial state. Use `--seed` to repeat the same scene edits.
