<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Robot policy examples

Run an exported velocity policy to make an H1 robot walk on flat ground.
Warp-NN runs the policy and PhysX simulates the robot, both on the CPU.

The policy library loads the model, configures and resets the robot, and matches the
policy to the robot's joints. It converts robot state into policy inputs and policy
outputs into robot commands. The example sets up the scene, assets, and viewer and
controls the simulation.
