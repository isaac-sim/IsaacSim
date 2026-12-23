<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Follow a target with cuMotion RMPflow

`main.py` uses cuMotion RMPflow to move Franka's `panda_hand` frame toward a Cartesian target. It
applies the controller's joint position targets through OvPhysX, together with the joint efforts that
cancel gravity on the controlled joints.

With a viewer, the target moves around `TARGET_POSITION` and a marker shows it; the marker offset
keeps the cube visible beside the hand. The amplitude and angular-speed constants control the
path's size and speed. A headless run holds the target at `TARGET_POSITION`, ends after
`STEP_COUNT` steps, and prints the measured tool-position error.

The Motion Generation collection overview explains viewer and headless behavior.
