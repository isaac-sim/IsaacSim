<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture multiple cameras

Render multiple camera views together and extract RGB images, 2D bounding boxes, and semantic labels. Write each
camera's frames to its own directory so images and annotations remain associated with their source camera.

Each camera is a sensor (`OmniSensorAPI`), and its render product names the RTX renderer's ID as its provider. One
sensor participant with a rendered provider (`make_render_provider`) keyed by that ID
renders every camera's product with one renderer step at each frame time and publishes each RenderVar as a sensor
output; the example reads each product's frame with `read_output_frames`. The cameras render no frame at time zero,
so frame 0 is the first frame time.
Read a composite output, such as `SemanticBoundingBox2DTight` or `SemanticIdMap`, by naming its fields in an `OutputSelection`.
The example passes its fields to `BasicWriter` as `{"tensors": {field: array}}`, the form `OvrtxOutput.extract` returns
without decoding, and the writer decodes the boxes and labels.

## Run

Use `--num-cameras` to select the number of camera views and `--num-frames` to select the number of frames per
camera.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
