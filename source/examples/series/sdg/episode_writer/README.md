<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Record falling-object episodes

Record falling objects as LeRobot v2 episodes with RGB video, poses, velocities, and simulation timestamps. Include
whether physics advanced for each sample, and save the scene so the recorded motion can be replayed.

The camera is a sensor (`OmniSensorAPI`) whose render product names the RTX renderer's ID as its provider.
A sensor participant with
a rendered provider (`make_render_provider`) renders it after physics at each frame time, and the example reads the frame with
`read_output_frames` with the objects' state at the same time. The sensor participant publishes no frame at time zero,
so each episode's first sample is the first frame after time zero, and the episode's `timestamp` starts there;
`timestamp_ns` keeps the simulation time. Physics has advanced by every sample, so the `simulation.running` action is
1 throughout.

## Run

1. Run `sdg.episode_writer` with `--output RECORDING_DIR`. Replace `RECORDING_DIR` with the absolute path of a
   new or empty directory, such as `/tmp/falling-episodes` on Linux.
2. Run `sdg.episode_replay` with `--recording RECORDING_DIR`. Use the same directory, which contains
   `replay/manifest.json` and `dataset/`.

If you omit `--output`, the example makes a directory with a name that starts with `episode_writer_` in the
system temporary directory. On Linux, this can be `/tmp/episode_writer_55cg6d7g`. Use the absolute path on
the `Output directory:` line in the terminal after the example completes.

Use `--overwrite` only in a directory dedicated to this example. It deletes all previous files,
including any you added, before writing. A failed run can leave partial output. No backup is made.
For older output without this example's `.isaacsim-output` marker, choose a new directory.

Use `--num-episodes` to select the number of
drops. Use `--max-frames` to limit how long each drop can take to settle.
