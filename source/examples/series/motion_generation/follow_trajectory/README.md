<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Follow a trajectory

`main.py` moves Franka from `_POSE_A` to `_POSE_B` and back. `Path` calculates a timed joint
trajectory from the waypoints and velocity and acceleration limits. `TrajectoryFollower` samples
that trajectory and the example applies its joint targets through OvPhysX.

Change the two seven-joint poses to change the arm's path, or adjust the limits in
`_make_trajectory` to change its speed. The fingers stay open at `_FINGER_POSITION`. The follower
samples the planned trajectory without using measured joint state. Viewer runs repeat the round
trip; headless runs finish after one cycle.

The Motion Generation collection overview explains viewer and headless behavior.
