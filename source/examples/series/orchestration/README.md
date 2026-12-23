<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Orchestration

A `Simulation` determines when physics and application logic run on an OVStage stage.
Each runs as a participant at its own rate. When participants are due at the same time,
the simulation runs them in a fixed order. It publishes each participant's output for
the others to read.

- **Schedule physics and monitoring at different rates** (`orchestration.falling_cube`) runs physics at 60 Hz
  and monitors the cube at 30 Hz.
- **Capture on an event** (`orchestration.capture_event`) renders one PNG when the cube contacts the
  ground or reaches a selected physics frame. A reactive participant saves the result.
- **View physics that runs in another process** (`viewer.remote_physics_viewer`) runs the viewer and
  renderer in the host while PhysX simulates the cube in a separate process.
- **Render and control a simulation from separate processes** (`orchestration.three_process_render`)
  renders the falling cube at 30 Hz in a second process. PhysX runs at 60 Hz in the host, and a third
  process controls the run.
