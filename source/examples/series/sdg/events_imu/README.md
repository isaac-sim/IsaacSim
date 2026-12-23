<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Capture on IMU events

Capture an RGB image when the magnitude of an IMU's specific force first rises above a threshold.
Specific force is acceleration minus gravity. It is near zero in free fall and rises on landing.

Run the IMU each time physics publishes a result. This lets it sample the updated state at the
same simulation time. Save the measurement that triggered the capture with the image.

The capture runs as a chain of participants at the event's simulation time:

1. **Physics** advances the box and publishes its transform.
2. **IMU**, a sensor participant triggered by physics, samples the completed step.
3. **Detector** reads the IMU's `SpecificForce` with `read_output_frames` and publishes an event on the first
   threshold crossing. Only that activation writes, so only it triggers the camera.
4. **Camera**, a sensor participant with a rendered provider (`make_render_provider`), renders the newly published pose through ovsensors and
   publishes the image as its `LdrColor` sensor output. The camera's product names `full.rtx`, the RTX renderer's ID,
   as its provider, and the camera samples at the physics rate, so every IMU sample time is a camera sample time.
5. **Capture** reads the frame, checks that it ends at the event time, and saves it with ovannotators'
   `BasicWriter`.

## Run

Use `--threshold` to set the specific-force magnitude that triggers capture.

Use `--output DIR` to select a new or empty directory. Omit it to create a temporary directory.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
