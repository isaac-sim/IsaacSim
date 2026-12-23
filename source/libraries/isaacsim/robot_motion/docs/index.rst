..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-robot-motion-library:

=====================
isaacsim-robot-motion
=====================

Use the ``isaacsim-robot-motion`` Python package to control robots and plan motion without Kit or
an Isaac Sim application. Choose a module for your task.

* ``isaacsim.robot_motion.policy`` runs Isaac Lab policies on the CPU or a CUDA device.
* ``isaacsim.robot_motion.controllers`` provides Ackermann, differential-drive, and holonomic
  controllers.
* ``isaacsim.robot_motion.motion_generation`` lets you follow trajectories, handle obstacles,
  query scenes, and connect a motion planner to the simulation world.
* ``isaacsim.robot_motion.cumotion`` includes cuMotion planners, trajectory tools, and
  configurations for Franka and UR10 robots.
* ``isaacsim.robot_motion.pink`` supports differential inverse kinematics with Pink, robot loading
  with Pinocchio, and joint and pose conversions on Linux x86_64. On this platform, the package
  installs Pink, Pinocchio, and OSQP as Python dependencies. The ``impl`` namespace supports
  compatibility imports.

The wheel remains platform-specific because it bundles the native cuMotion runtime.

.. note::

   On Linux and Windows x86-64, cuMotion 2.0.0 requires an Ampere or newer NVIDIA GPU
   and an R580 or newer NVIDIA driver.

The corresponding CMake package group is named ``isaacsim_robot_motion``.

.. _isaacsim-robot-motion-native-motion-generation:

Native motion generation
------------------------

``SceneQuery``, ``ObstacleStrategy`` and ``WorldBinding`` receive an explicit
``isaacsim.context.usd.UsdContext`` context. While you use these objects, keep that context open.
For geometry queries, you must currently use ``Backend.OPENUSD``. The bounding-box and scene-query
operations do not support OvStage contexts. For state containers and trajectory utilities, a stage
is not necessary.

States, controllers, and trajectories share a ``RobotSpec`` declaring ordered joint and site
names and typed ``SignalKey`` values. Use ``controller.robot_spec`` when constructing a
``RobotState`` for that controller. State layouts must match the spec; quantities may select subsets of
joints or sites. Spatial states support forces, moments, and force application positions.
Represent root and link frames as named sites; ``RootState`` and the separate ``root`` and
``links`` fields are removed. Pass the spec to ``IsaacLabPolicyController``. Its ``root_site_name`` selects a site
from the spec for base measurements and commands and defaults to ``"root"``.

Controller ``forward()`` and ``reset()`` calls use keyword-only ``estimated_state``,
``setpoint_state``, and ``t`` arguments. States may be omitted; each controller documents
which inputs it requires. The timestamp ``t`` must be supplied.

Motion-generation states, world-interface poses, holonomic wheel geometry, and pose-conversion helpers use ``xyzw`` quaternions. ``WorldBinding`` reads native Client poses in that order.
Conversions to solver representations happen inside the solver adapters.
``PinkIKController`` accepts native ``xyzw`` state targets. Position-only and
orientation-only targets preserve the other component of the previous requested
pose, falling back to the measured pose when no target has been set.

Pink normalizes finite, nonzero target quaternions and rejects invalid poses.
Partial posture targets update the named controlled joints while preserving the
remaining joint targets. Solver failures, including unavailable backends and
excessive joint-limit violations, propagate to the caller. Small measured
joint-limit overshoots are clipped before solving; ``joint_limit_tolerance``
defaults to ``1e-3`` radians for revolute joints or meters for prismatic joints.
Set it to zero to disable this tolerance.

The example defines geometry, binds its stage explicitly, and finds the colliders in a box:

.. literalinclude:: snippets/scene_query.py
   :language: python
   :start-after: # [start-scene-query]
   :end-before: # [end-scene-query]

.. _isaacsim-robot-motion-compatibility-imports:

Migrate experimental imports
----------------------------

Replace ``isaacsim.robot_motion.experimental.motion_generation`` imports with
``isaacsim.robot_motion.motion_generation``. The experimental motion-generation namespace
is no longer supplied by ``isaacsim-deprecated``.

Pass the stage context explicitly to scene APIs. Reorder quaternion inputs from
``[w, x, y, z]`` to ``[x, y, z, w]``, including cuMotion pose methods and Pink's direct
SE3 conversion helpers and holonomic wheel-geometry arguments.
