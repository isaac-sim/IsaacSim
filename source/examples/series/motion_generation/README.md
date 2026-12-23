<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Motion generation

These examples use public motion-generation controllers in OvPhysX simulations. They drive mobile
bases, track Cartesian targets, follow joint trajectories, and coordinate a pick-and-place task with
a Franka Panda robot.

## Running the motion examples

Each example opens an Electron viewer. Installing `isaacsim-viewer` also installs
`isaacsim-application-runtime`, which supplies Electron. Call `main(visible=False)` to run without
a window and finish after the example's bounded task.

Control and physics run at 60 Hz. Viewer runs also render at 60 Hz and wait for the first image
before motion starts. Headless runs sample CPU images at 2 Hz and advance without wall-clock
pacing. Each generator yield lets the next physics step run. Context managers close the viewer,
renderer, and simulation when the run ends.
