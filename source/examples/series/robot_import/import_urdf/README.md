<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Import a URDF robot

`main.py` writes a two-joint arm described in URDF and converts it with the URDF importer. The
configuration enables visual-mesh decimation with a 1 mm maximum mean error, then runs the default
asset-transformer profile to package the robot with `physx` and `mujoco` Physics variants. To select
an output directory, pass `--output-dir DIR`. Otherwise, the example writes to a new temporary
directory.
