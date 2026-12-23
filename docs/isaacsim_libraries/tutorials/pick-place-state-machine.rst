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

.. _isaacsim-libraries-tutorial-pick-place-state-machine:

Compose a pick-and-place state machine
======================================

Use a Franka Panda robot to stack a cube and then move it to a second location. A finite-state
machine uses the measured robot and cube state to decide when to start each phase.
cuMotion RMPflow controls the arm.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Divide a physical manipulation task into bounded phases.
* Advance phases from measured convergence, grasp, carry, release, and settling conditions.
* Convert a task-level grasp point into a Cartesian RMPflow target.
* Combine arm and gripper commands without coupling task logic to the physics loop.
* Validate a manipulation task from object, robot, and rendered state.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-prerequisites:

Prerequisites
-------------

* Complete :doc:`Generate manipulator motion from trajectories and targets <manipulator-motion>`.
* For CLI commands, install :ref:`isaacsim-cli <isaacsim-libraries-cli>`. Run from the
  same workspace directory throughout this tutorial.
* For source commands, :ref:`build the libraries <isaacsim-libraries-build-libraries>`. Run from the
  repository root.
* Use a graphical desktop for the interactive run. The bounded test uses offscreen rendering.
* Let the example resolve the Franka Panda asset, or set ``ISAACSIM_ASSET_ROOT`` to another
  asset root.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-examples:

Example used
------------

.. include:: _examples/pick-place-state-machine.txt

.. _isaacsim-libraries-tutorial-pick-place-state-machine-run:

Build and run the example
-------------------------

Run the example:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run motion_generation.pick_place_state_machine

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build motion_generation.pick_place_state_machine
               ./isaacsim-cli.sh run motion_generation.pick_place_state_machine

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build motion_generation.pick_place_state_machine
               .\isaacsim-cli.bat run motion_generation.pick_place_state_machine

The viewport shows the robot as it puts the blue cube on the orange cube. Then the robot moves the
blue cube to a new position on the ground. Close the viewer window after both transfers finish.

.. image:: ../_static/videos/isim_7.0_base_tut_viewport_pick_place_state_machine.webp
   :alt: Franka Panda robot stacking the blue cube on the orange cube, then unstacking it.
   :width: 800
   :align: center

.. _isaacsim-libraries-tutorial-pick-place-state-machine-phases:

Model the task as bounded phases
--------------------------------

One transfer separates approach, grasp, carry, release, and settling into phases with one guarded
outgoing transition each:

.. figure:: ../images/isim_7.0_base_tut_external_pick_place_state_machine_phases.svg
   :alt: Approach contains approach_pick and descend_pick. Grasp contains grasp. Carry contains lift, approach_place,
         and descend_place. Release contains release and retreat. Settle contains settle and done.
   :align: center
   :width: 100%

   Each physical action contains the exact phase names used by ``state_machine.py``.

The transition graph keeps the order, guard, and timeout for every active phase in one declarative
structure:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/pick_place_state_machine/state_machine.py
   :language: python
   :start-after: <start-phase-graph-snippet>
   :end-before: <end-phase-graph-snippet>

A timeout turns stalled motion into a clear failure. Without a bound, an unreachable target, lost
grasp, or invalid controller command could leave the example running indefinitely.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-guards:

Advance from measured guards
----------------------------

The state machine receives task measurements instead of physics or controller objects:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/pick_place_state_machine/state_machine.py
   :language: python
   :start-after: <start-guard-input-snippet>
   :end-before: <end-guard-input-snippet>

On each physics step, ``tick`` rejects invalid time or measurements. It enforces the current phase
timeout and detects a lost carried cube. It evaluates a maximum of one transition:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/pick_place_state_machine/state_machine.py
   :language: python
   :start-after: <start-tick-snippet>
   :end-before: <end-tick-snippet>
   :dedent: 4

Guards combine several kinds of evidence:

* In motion phases, position and orientation error must stay within tolerance.
* For grasp, four conditions must be met: converged motion, plausible finger separation, proximity
  to the cube, and a gripper dwell.
* For lift, both tool convergence and measured cube rise are necessary.
* Carry phases fail if the cube remains too far from the grasp point.
* For settle, placement error, linear speed, and angular speed must remain below thresholds.

The shared stability dwell prevents one favorable sample from advancing a phase. A failed sample
restarts the dwell period.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-control:

Connect task state to motion control
------------------------------------

A ``PythonParticipant`` generator observes the robot and cubes. It asks the state machine for the
current grasp target and gripper decision. Then it applies the RMPflow command. It yields so the
scheduled physics and rendering participants can advance before the next observation:

.. figure:: ../images/isim_7.0_base_tut_external_pick_place_state_machine_data_flow.svg
   :alt: The loop observes the robot and cubes, chooses the next task phase, moves the arm and gripper, advances
         physics, and repeats.
   :align: center
   :width: 100%

   Observe, select, command, and simulate once per physics step.

This excerpt shows one iteration of the control loop in the ``_run()`` generator in ``main.py``.
The loop converts measured state into ``GuardInput``. When the phase target changes, it resets
RMPflow. It combines the arm result with the finger state from the state machine. Then it applies
the complete articulation commands and the arm's gravity compensation.

.. literalinclude:: ../../../../../source/examples/series/motion_generation/pick_place_state_machine/main.py
   :language: python
   :start-after: <start-pick-place-step-snippet>
   :end-before: <end-pick-place-step-snippet>
   :dedent: 12

The Franka asset's arm drives are softer than in earlier versions of the asset. With their gains alone, gravity holds
the hand a few centimeters from its target, and the position guards never pass. Like the robot's own controller, the
loop therefore applies the joint efforts that cancel gravity in the measured configuration.

State-machine target positions refer to the pinch center, while RMPflow controls ``panda_hand``.
The controller loop uses the grasp orientation and the fixed hand-to-grasp offset to convert
each pinch-center target into a hand position.

Only the ground is registered as a cuMotion planning obstacle. The cubes still collide through
OvPhysX. This makes the grasp and stack physical. However, RMPflow does not plan collision-free
motion around the cubes themselves.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-reuse:

Reuse one transfer for stack and unstack
----------------------------------------

Before each transfer, ``main.py`` measures the moving cube and calls ``fsm.reset`` with new
world-space pick and place positions. The first destination is one cube height above the support
cube. The second is a ground position. The phase graph and guards do not change.

This separation keeps reusable task policy in ``state_machine.py`` and scene-specific observation
and actuation in ``main.py``. To change the final placement, update ``_UNSTACK_DESTINATION``. Keep
its Z coordinate at half the cube size for a ground placement. Update the applicable expected
position in ``test.py``.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-verify:

Verify the workflow
-------------------

Run the example tests:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test motion_generation.pick_place_state_machine

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test motion_generation.pick_place_state_machine

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test motion_generation.pick_place_state_machine

The ``test.py`` file attaches test-specific observers to the bounded stack-and-unstack task. It
verifies grasp, lift, carry, release, settling, support-cube stability, final placement, and
changing rendered frames independently of the state machine's completion messages.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-tradeoffs:

Tradeoffs
---------

* A finite-state machine makes phases, failure bounds, and recovery points explicit, but the number
  of transitions
  grows as task branching increases.
* Finger position and cube motion give a portable grasp signal, but they cannot report contact
  force. If force thresholds are necessary for the task, add a force or contact sensor.
* Fixed grasp offsets are concise for one known object. Use object-relative grasp generation for
  varied shapes and poses.
* Register all collision geometry that the motion policy must avoid. Physics collision alone does
  not make the planned path collision-free.

.. _isaacsim-libraries-tutorial-pick-place-state-machine-next:

Next steps
----------

Add an explicit recovery state for a lost grasp. Alternatively, use :doc:`Derive sensor readings
from physics state <physics-sensor-readings>` for measurement-driven checks independent of the task
graph.
