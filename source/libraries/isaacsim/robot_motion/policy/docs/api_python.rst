.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

Python API
==========

Use the public module facade. Observation, action, and robot-state values use
float32 on the configured Warp device. Joint-index metadata and fault flags use
int32; joint-validity masks use booleans. Model observations and actions have
explicit batch axes ``(1, O)`` and ``(1, A)``. Motion-generation joint storage has
shape ``(3, N)``; the named root site stores position/velocity and XYZW orientation
arrays with shapes ``(1, 3)`` and ``(1, 4)``.

.. automodule:: isaacsim.robot_motion.policy
   :members:
   :undoc-members:
