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

.. _isaacsim-libraries-tutorial-manipulator-motion:

Generate manipulator motion from trajectories and targets
==========================================================

Move a Franka Panda robot in two ways. First, calculate a timed sequence of joint poses.
Then use the robot's measured state to initialize cuMotion RMPflow and move the robot
toward a Cartesian target.

.. _isaacsim-libraries-tutorial-manipulator-motion-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Build complete joint poses without assuming articulation degree-of-freedom (DOF) order.
* Convert joint-space waypoints into a velocity- and acceleration-limited trajectory.
* Express a Cartesian goal as a named tool-frame state.
* Reset and advance cuMotion RMPflow from measured robot state.
* Select between planned joint motion and reactive Cartesian control.

.. _isaacsim-libraries-tutorial-manipulator-motion-prerequisites:

Prerequisites
-------------

* For CLI commands, install :ref:`isaacsim-cli <isaacsim-libraries-cli>`. Run from the
  same workspace directory throughout this tutorial.
* For source commands, :ref:`build the libraries <isaacsim-libraries-build-libraries>`. Run from the
  repository root.
* Use a graphical desktop for interactive runs. The bounded tests use offscreen rendering.
* Let the examples resolve the Franka Panda asset, or set ``ISAACSIM_ASSET_ROOT`` to another
  asset root.

.. _isaacsim-libraries-tutorial-manipulator-motion-examples:

Examples used
-------------

.. include:: _examples/manipulator-motion.txt

.. _isaacsim-libraries-tutorial-manipulator-motion-choose:

Choose a motion representation
------------------------------

.. list-table::
   :header-rows: 1
   :widths: 25 35 40

   * - Workflow
     - Use it when
     - Controller behavior
   * - Joint trajectory
     - You know the joint-space waypoints and limits before execution.
     - Samples a fixed, time-parameterized path. Each cycle resets the trajectory clock.
   * - Cartesian target
     - You know the desired tool pose and can update it while the robot moves.
     - RMPflow computes joint commands from the Cartesian target on each physics step.

Neither representation is best for all tasks. The task, available constraints, and required
response to state changes determine the selection.

.. _isaacsim-libraries-tutorial-manipulator-motion-trajectory:

Generate a joint trajectory
---------------------------

Resolve complete poses by name
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The Franka articulation reports its complete DOF order. Build each pose by joint name so that motion
does not depend on the array positions of the seven arm joints and two finger joints:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/follow_trajectory/main.py
   :language: python
   :start-after: <start-joint-pose-snippet>
   :end-before: <end-joint-pose-snippet>

Time-parameterize the waypoints
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The example constructs a ``Path`` through pose A, pose B, and pose A again. It then computes a
minimal-time joint trajectory within the velocity and acceleration limits assigned to each DOF:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/follow_trajectory/main.py
   :language: python
   :start-after: <start-plan-trajectory-snippet>
   :end-before: <end-plan-trajectory-snippet>

An explicit CPU device prevents the default Warp CUDA device from moving these small control arrays
to the GPU.

Follow the trajectory
^^^^^^^^^^^^^^^^^^^^^

``TrajectoryFollower`` samples the trajectory at simulation time. The example applies each result
with its joint indices through the final sample. On the next sample, the follower emits only its
completion signal, and the example finishes the cycle.

This loop is part of the ``_run()`` generator in ``main.py``. Each ``yield`` gives control to the
physics participant, which advances OvPhysX and publishes measured transforms before rendering.

.. literalinclude:: ../../../../../source/examples/series/motion_generation/follow_trajectory/main.py
   :language: python
   :start-after: <start-follow-trajectory-snippet>
   :end-before: <end-follow-trajectory-snippet>
   :dedent: 4

This is open-loop trajectory sampling: the follower uses the planned trajectory and simulated time.
The physics engine determines the measured motion. Gravity would hold the arm below the commanded
joint positions, so each step also applies the joint efforts that cancel gravity in the measured
configuration. The test checks that Franka reaches both poses and returns.

.. _isaacsim-libraries-tutorial-manipulator-motion-target:

Follow a Cartesian target
-------------------------

Express named target and measured states
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

RMPflow must have a target for a named site and the measured robot joint state. The Follow Target
example names the ``panda_hand`` tool frame in both the loaded robot configuration and the setpoint:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/follow_target/main.py
   :language: python
   :start-after: <start-tool-setpoint-snippet>
   :end-before: <end-tool-setpoint-snippet>
   :dedent: 8

Names keep the site and joint values attached to their spaces, so the motion-generation API can map
controller output to the corresponding articulation DOFs.

Initialize cuMotion RMPflow
^^^^^^^^^^^^^^^^^^^^^^^^^^^

Load the tuned Franka description. Create the world interface. Initialize the controller from
measured state:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/follow_target/main.py
   :language: python
   :start-after: <start-initialize-rmpflow-snippet>
   :end-before: <end-initialize-rmpflow-snippet>
   :dedent: 4

The world-to-robot-root transform tells RMPflow how to interpret the world-space Cartesian goal. A
reset from measured articulation state prevents the controller from using an assumed initial joint
configuration.

Apply Cartesian commands
^^^^^^^^^^^^^^^^^^^^^^^^

The generator evaluates RMPflow and writes its joint values into a complete articulation target
that starts from the measured positions. The scheduler then advances physics, publishes measured
transforms, and renders the result:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/follow_target/main.py
   :language: python
   :start-after: <start-command-robot-snippet>
   :end-before: <end-command-robot-snippet>

The command also applies the joint efforts that cancel gravity in the measured configuration on the
controlled joints. Without them, gravity holds the tool a few centimeters from its target.

The interactive run updates the target along a bounded path. A headless run holds the target
fixed; the test computes tool position from measured joint state and forward kinematics.

.. image:: ../_static/videos/isim_7.0_base_tut_viewport_follow_target.webp
   :alt: Franka Panda robot moving its end effector to follow a red target cube.
   :width: 800
   :align: center

.. _isaacsim-libraries-tutorial-manipulator-motion-run:

Run the workflows
-----------------

Run the joint trajectory:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run motion_generation.follow_trajectory

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build motion_generation.follow_trajectory
               ./isaacsim-cli.sh run motion_generation.follow_trajectory

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build motion_generation.follow_trajectory
               .\isaacsim-cli.bat run motion_generation.follow_trajectory

Run the Cartesian target follower:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run motion_generation.follow_target

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build motion_generation.follow_target
               ./isaacsim-cli.sh run motion_generation.follow_target

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build motion_generation.follow_target
               .\isaacsim-cli.bat run motion_generation.follow_target

Close the viewer window to end the interactive run.

.. _isaacsim-libraries-tutorial-manipulator-motion-verify:

Verify the workflows
--------------------

Run the tests for both examples:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test motion_generation.follow_trajectory
         isaacsim-cli test motion_generation.follow_target

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test motion_generation.follow_trajectory
               ./isaacsim-cli.sh test motion_generation.follow_target

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test motion_generation.follow_trajectory
               .\isaacsim-cli.bat test motion_generation.follow_target

The Follow Trajectory ``test.py`` checks both configured poses, measured articulation travel, the
return to pose A, and changing rendered frames. The Follow Target ``test.py`` checks measured
tool-position error and confirms that the rendered frame changes as Franka moves.

.. _isaacsim-libraries-tutorial-manipulator-motion-tradeoffs:

Tradeoffs
---------

* A joint trajectory gives explicit timing and predictable interpolation, but it does not react to a
  moving Cartesian goal within a cycle.
* RMPflow reacts to a new Cartesian target and measured articulation state. However, the target must
  remain reachable, and the controller must have an accurate robot and world model.
* The Follow Target example tracks an unobstructed point. Register relevant collision geometry with
  the world interface before using the same pattern around obstacles.

Change the trajectory poses or limits to study timing and tracking error. Change ``TARGET_POSITION``
or the interactive target amplitudes to explore the reachable Franka workspace. Then run the
applicable test again.

.. _isaacsim-libraries-tutorial-manipulator-motion-next:

Next steps
----------

Continue with :doc:`Compose a pick-and-place state machine <pick-place-state-machine>` to select
Cartesian targets and gripper commands from measured task state.
