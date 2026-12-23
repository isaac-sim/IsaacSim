<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Register a custom writer

Register a custom writer that saves per-frame bounding-box counts, labels, and minimum and mean depth. Compute these
values from the extracted depth and labelled bounding boxes, then pass the same captured data to the COCO writer to
also save RGB images and bounding-box annotations.

## Run

Use `--num-frames` to select the number of frames to write.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
