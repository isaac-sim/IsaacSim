<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Read joint state from an articulation

`main.py` simulates the **SimpleArticulation** asset and reports each degree of freedom's name,
position, velocity, and measured effort.

The example reads the articulation's DOF positions, velocities, and efforts into a joint state
sample, `JointStateSample` from `isaacsim.sensors.models`, and checks it with its `is_usable()`, as
the built-in joint state sensor does. Revolute values use radians, radians per second, and
newton-meters; prismatic values use meters, meters per second, and newtons. Effort is the measured
joint force projected onto each degree of freedom, obtained with `get_dof_projected_joint_forces()`.
`get_dof_efforts()` reports commanded actuation, which is zero for the example's velocity drives.
