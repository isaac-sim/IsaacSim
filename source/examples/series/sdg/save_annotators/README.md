<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Save annotator outputs

Save rendered images, segmentation masks, bounding boxes, camera parameters, and ID maps with `BasicWriter`. Render
each frame with a camera sensor, read the requested outputs, and let the writer encode and save them.

The camera is a sensor (`OmniSensorAPI`), and its render product names the RTX renderer's ID as its provider. A
sensor participant with a rendered provider (`make_render_provider`) keyed by that ID
renders it through ovsensors and publishes each RenderVar as a sensor output, which the example reads with
`read_output_frames`. Images are simple outputs; bounding boxes, ID maps and `CameraParams` are composite outputs.
Read a composite output, such as `SemanticBoundingBox2DTight` or `SemanticIdMap`, by naming its fields in an `OutputSelection`.
The example passes its fields to `BasicWriter` as `{"tensors": {field: array}}`, the form `OvrtxOutput.extract` returns
without decoding, and the writer decodes the boxes, ID maps and camera parameters.

## Run

Use `--num-frames` to select the number of frames to write.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
