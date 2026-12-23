<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Visualize the simulation

This example publishes a falling cube's simulated transforms to OVStage and renders them in an
interactive viewport. To look, drag with the right mouse button. To fly, hold the right button with
WASD/QE. To orbit, Alt-drag. To dolly, scroll. To finish, close the window.

`main.py` attaches the viewer interaction participant (`viewer.control`), the task controller
(`PythonParticipant`), physics, and rendering in that order. The viewer delivers completed images
independently of simulation steps. Each generator yield lets the next physics step run. Participant
configurations specify the rates. The owner loop advances the simulation and limits interactive runs
to 60 Hz.

During Electron startup, the task controller and physics stay suspended until the viewer shows the
first image. Headless tests run physics and the task controller at 60 Hz. They run viewer
interaction and CPU image rendering at 2 Hz, without wall-clock pacing. Interactive runs schedule
all participants at 60 Hz and share GPU textures without CPU readback.

Installing `isaacsim-viewer` also installs `isaacsim-application-runtime`. This package
supplies Electron for interactive viewing. Headless tests do not launch Electron.
