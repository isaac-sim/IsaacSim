<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Synthetic data generation

Self-contained examples of rendering, annotation writing, episode recording and replay, and event capture with
ovannotators.

Most examples render a camera sensor with the sensor participant of `isaacsim.sensors.participant`, which publishes
each RenderVar as a sensor output, and pass the outputs to an ovannotators writer. The sensor participant publishes no
frame at time zero, so the first frame is the first frame time after it. For direct OVRTX capture, use
`sdg.capture_without_simulation` to capture scene edits at time zero or
`sdg.capture_while_paused` to capture temporary variants between physics steps.
`print_annotators`, `dataset_writers` and `custom_writer` also render with OVRTX directly to get annotations that
`OvrtxOutput` decodes into records.

## Examples

- `sdg.print_annotators`: print image dimensions, value ranges, bounding-box fields, and ID maps.
- `sdg.save_annotators`: save images, segmentation masks, bounding boxes, camera parameters, and ID maps.
- `sdg.capture_without_simulation`: save the initial RGB image and randomized cube positions and colors at time zero.
- `sdg.multiple_cameras`: save RGB, 2D boxes, and labels in separate directories for each camera.
- `sdg.dataset_writers`: write the same frames in multiple dataset formats, each in its own directory.
- `sdg.custom_writer`: write per-frame bounding-box counts, labels, and minimum and mean depth to JSON lines.
- `sdg.episode_writer`: record RGB video, object poses, velocities, timestamps, and a physics-advance flag.
- `sdg.episode_replay`: restore recorded object poses and render RGB images and video without physics.
- `sdg.events_contact`: save RGB, 2D boxes, labels, and measured forces at each box's first contact.
- `sdg.capture_while_paused`: capture color variants before a cube falls, in midair, and at floor contact.
- `sdg.events_proximity`: save RGB, 2D boxes, labels, and raycast distances on near-range entry.
- `sdg.events_imu`: save RGB and the IMU measurement when specific-force magnitude crosses a threshold.

## Find saved output

`sdg.print_annotators` writes only to the terminal. The examples that save files print an `Output directory:`
line with the absolute path after a successful run. Use `--output DIR` to select a new or empty directory.
If you omit this option, the example makes a new temporary directory. Keep this directory for this example only.

## Replace a previous run

**Back up anything you want to keep first.** With `--overwrite`, the example deletes all previous
files and subdirectories before it starts writing, including files you added. It makes no backup.
A shorter run leaves only the new frames or episodes.

Each example records its name in `.isaacsim-output`. Keep this file. Only the same example can
clear the directory. For an older dataset without a marker, choose a new directory. Keep replay
output separate from the recording.

Use a dedicated local directory. Avoid nested mounts and bind mounts that expose its contents
at other paths. A second path to a file does not protect it from deletion. Close other programs
that use the output before overwriting it.

If deletion or generation fails, the directory can contain partial data. Once the writer exits,
retry with `--overwrite` to clear it and start again. If the marker is missing or incomplete,
choose a new directory.

## Requirements

Rendering requires an NVIDIA RTX GPU. Video encoding also requires NVENC. Each example declares its dependencies in
`isaacsim.toml`.
