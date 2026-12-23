<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Import an MJCF robot

`main.py` writes a two-finger gripper in MJCF. An equality constraint couples its fingers. The
example converts the gripper with the MJCF importer. The configuration enables visual-mesh
decimation with a 1 mm maximum mean error and converts the constraint into a Newton mimic joint. It
then runs the default asset-transformer profile to package the robot with `physx` and `mujoco`
Physics variants. To select an output directory, pass `--output-dir DIR`. Otherwise, the example
writes to a new temporary directory.
