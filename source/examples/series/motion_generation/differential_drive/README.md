<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Differential drive controller

`main.py` drives a Clearpath DD100 in a circle with `DifferentialDriveController` and shows the
motion in the Electron viewer. The controller converts forward speed in meters per second and yaw
rate in radians per second into left and right wheel speeds.

Change `LINEAR_SPEED` and `YAW_RATE` to change the motion. Set `YAW_RATE` to zero to drive straight,
set `LINEAR_SPEED` to zero to turn in place, or use a negative `LINEAR_SPEED` to reverse.
`WHEEL_RADIUS` and `WHEEL_BASE` describe the robot's geometry. The example applies the controller's
named wheel targets by joint index and prints the commanded and measured left/right wheel speeds
and planar displacement after `STEP_COUNT` steps in the viewer (seven simulated seconds by
default). Displacement is the straight-line change in position, so it can be small after a full
circle. The robot continues driving after the report until you close the window.

Pass `-- --headless` after the example ID to run without a window. The example reports after half
a turn or `STEP_COUNT` steps, whichever comes first, then exits. Check the signed Y displacement
to distinguish a left turn from a right turn at the default speed.

The Motion Generation collection overview explains viewer and headless behavior.
