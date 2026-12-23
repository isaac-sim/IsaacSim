<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Holonomic drive controller

`main.py` drives the NVIDIA Kaya with `HolonomicController` and shows the motion in the Electron
viewer. `COMMAND` contains forward speed and lateral speed in meters per second, followed by yaw
rate in radians per second.

Change `COMMAND` to move sideways or combine translation and rotation. The wheel positions,
orientations, radius, and roller angle describe the referenced Kaya asset; check these values if
you select another robot asset. The controller's wheel targets are applied by joint index. After
`STEP_COUNT` steps, the example prints the commanded speeds, measured speeds, and displacement.

The Motion Generation collection overview explains viewer and headless behavior.
