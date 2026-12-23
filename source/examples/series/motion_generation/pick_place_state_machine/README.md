<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Pick-and-place state machine

`main.py` uses cuMotion RMPflow to stack a blue cube on an orange cube, then move the blue cube
to a separate location. `state_machine.py` decides when to approach, grasp, lift, place, release,
and retreat from measured robot and object state.

The transition guards require the hand to reach its target, the fingers to grasp the cube, and the
placed cube to settle. Each phase has a time limit, and a sustained loss of the carried cube ends
the task with an error. Change the initial block positions or `_UNSTACK_DESTINATION` to change
the task. `_HAND_TO_GRASP_POSITION` locates the pinch center relative to the hand frame.

Both viewer and headless runs perform the two transfers. The viewer keeps the completed scene
open for camera navigation.

The Motion Generation collection overview explains viewer and headless behavior.
