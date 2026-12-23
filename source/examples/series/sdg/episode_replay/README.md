<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Replay recorded episodes

Load the scene saved by `episode_writer` and apply recorded object positions and orientations in timestamp order.
Render these poses without running physics and save the replay as RGB images and a video.

The replay's camera is a sensor. The example makes the recorded product's camera a sensor (`OmniSensorAPI`) with the
episode's frame rate, and names the RTX renderer's ID as the product's provider, so a sensor participant with a rendered
provider (`make_render_provider`) keyed by that ID renders it through ovsensors.
Before each step, the example writes the next sample's world poses, then steps to the sample's recorded
`timestamp_ns`, so the camera renders them at that time. It reads the frame with `read_output_frames`, checks its time,
and writes it with ovannotators' `BasicWriter`.

Recorded timestamps must be frame times of the manifest's frame rate after time zero, as `sdg.episode_writer` records
them: the sensor participant publishes no frame at time zero.

## Run

1. Run `sdg.episode_writer` with `--output RECORDING_DIR`. Replace `RECORDING_DIR` with the absolute path of a
   new or empty directory, such as `/tmp/falling-episodes` on Linux. If you omit `--output`, copy the absolute
   path from its `Output directory:` line.
2. Run `sdg.episode_replay` with `--recording RECORDING_DIR`. Use the same directory: it contains
   `replay/manifest.json`. The replay command fails without `--recording`.

Use `--episode INDEX` to select an episode. Use `--output DIR` to save the replay to a new or empty directory.
If you omit `--output`, the example saves the replay to a new temporary directory. The terminal shows its
absolute path on the `Output directory:` line.

Keep the recording outside the replay output, including through bind mounts.
Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.
