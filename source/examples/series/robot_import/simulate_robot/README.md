<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Simulate an imported robot

`main.py` imports a two-joint arm from URDF with position drives. It references the result into a
scene with the `physx` Physics variant selected. It simulates the arm with OvPhysX for four seconds.
Then it prints how close each joint came to its target.

To keep the imported package, pass `--output-dir DIR`. Otherwise, the example writes to a new
temporary directory.
