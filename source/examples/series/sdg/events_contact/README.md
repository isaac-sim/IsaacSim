<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture on contact events

After each physics step, compare the magnitude of each box's net contact force with the
threshold. When a box first exceeds the threshold, capture an RGB image and object annotations.
Record which boxes triggered the capture. Each box triggers only once, even if it stays in contact.

A detector participant runs after physics and publishes an event on each first contact. Only those activations
write, so only they trigger the camera: a sensor participant with a rendered provider (`make_render_provider`) that renders the newly
published poses through ovsensors at the event's time. A capture participant reacts to the camera, reads the frame
with `read_output_frames`, checks that it is at the event's time, and writes it.
Read a composite output, such as `SemanticBoundingBox2DTight` or `SemanticIdMap`, by naming its fields in an `OutputSelection`.
The example passes its fields to `BasicWriter` as `{"tensors": {field: array}}`, the form `OvrtxOutput.extract` returns
without decoding, and the writer decodes the boxes and labels.

## Run

Use `--num-boxes` to select the number of falling boxes and `--force-threshold` to set the minimum contact force
that triggers capture.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
