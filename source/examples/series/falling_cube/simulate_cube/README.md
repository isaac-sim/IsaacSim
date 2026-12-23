<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Simulate a cube

`main.py` creates a cube with Client Prims. It adds collision and rigid-body behavior with Client
Physics, then simulates the fall with OvPhysX. One `LocalContext` serves the complete example.
It authors through OpenUSD until `finalize()`. A `Simulation` then steps a `PhysicsParticipant` at
60 Hz, and an application participant reads the cube's simulated pose after each physics step.
