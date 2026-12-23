<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Write frames in multiple dataset formats

Write the same rendered scene in dataset formats including COCO, BOP, CenterPose, DOPE, and YCB-Video. Combine the
writers' required renderer outputs, extract each frame once, and pass that data to every writer, with a separate
output directory for each format.

## Run

Use `--writers` to select writer registry names; omit it to run every registered frame writer. Use `--num-frames` to
select the number of frames.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
