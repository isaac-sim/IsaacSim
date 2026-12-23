<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Follow a target with Pink IK

Move a Franka Panda's fingertips toward a red target with Pink differential inverse kinematics.
The controller reads the measured joint state on each physics step and sends joint position
and velocity commands to OvPhysX. Gravity compensation supports the arm, while a posture task
keeps it near its initial reaching configuration.

## Requirements

Use Linux x86-64 with Python 3.12. OpenGL uses a GPU when available. On hosts without a GPU,
install Mesa's `libegl-mesa0` package for software rendering at lower frame rates. The library dependencies
supply Pink, Pinocchio, and OSQP. The Franka USD asset must be available from the configured Isaac
Sim asset root. Interactive viewing uses `isaacsim-viewer`, which installs the shared Electron runtime.

## Behavior

The viewer shows a moving target. The target marks the midpoint between the fingertips; the example
converts that position to a `panda_hand` goal using the hand-to-fingertip offset. The hand points
downward with a fixed native `xyzw` orientation. The robot base is fixed at the world origin.
Close the viewer to stop.

The front-side camera shows the arm and target. The robot starts with its fingertips at the first
target pose. Physics holds that pose while the viewer opens, and the target starts moving after the
first viewer frame is ready. Control and physics run at 60 Hz. The example prints the measured
fingertip error after six seconds and follows reachable targets without obstacle avoidance.

## Validation

The `headless` test runs a fixed target for six simulated seconds, checks that the fingertips reach
within 3 cm, and verifies that rendered input ordinals advance with consistent image dimensions.
It also checks startup alignment and six seconds of moving-target tracking within 3 cm after
display startup. The test captures images without opening Electron.
