<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture on proximity events

After advancing physics, cast upward rays from the ground at sensor sampling times to measure object distances.
Capture RGB and object annotations when an object enters the near range, and record the triggering distance. Allow
another capture only after the ray misses or the distance exceeds the threshold plus the hysteresis margin.

A detector participant runs after physics, samples the rays at the sensor rate, and publishes an event on each
near-range entry. Only those activations write, so only they trigger the camera: a sensor participant with
a rendered provider (`make_render_provider`) that renders the newly published poses through ovsensors at the event's time. A capture
participant reacts to the camera, reads the frame with `read_output_frames`, checks that it is at the event's
time, and writes it.
Read a composite output, such as `SemanticBoundingBox2DTight` or `SemanticIdMap`, by naming its fields in an `OutputSelection`.
The example passes its fields to `BasicWriter` as `{"tensors": {field: array}}`, the form `OvrtxOutput.extract` returns
without decoding, and the writer decodes the boxes and labels.

## Run

Use `--sensor-hz` to select the sampling rate and `--threshold` to set the near range. `--hysteresis` sets how far
an object must leave that range before another capture is allowed.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
