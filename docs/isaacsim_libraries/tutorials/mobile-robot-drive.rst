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

.. _isaacsim-libraries-tutorial-mobile-robot-drive:

Control differential-drive and holonomic-drive robots
======================================================

Learn how differential-drive and holonomic-drive robots turn a command to move or rotate
into target wheel speeds. Apply the controller outputs to the simulated robots, then check
the motion of the wheels and the robot body.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Select a drive model from the motion a mobile robot must support.
* Express planar motion as a named control-point state.
* Configure ``DifferentialDriveController`` and ``HolonomicController`` from robot geometry.
* Map named wheel commands to articulation degrees of freedom (DOFs).
* Validate controller output against measured wheel velocities and body motion.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-prerequisites:

Prerequisites
-------------

* For CLI commands, install :ref:`isaacsim-cli <isaacsim-libraries-cli>`. Run from the
  same workspace directory throughout this tutorial.
* For source commands, :ref:`build the libraries <isaacsim-libraries-build-libraries>`. Run from the
  repository root.
* Use a graphical desktop for the interactive runs. The tests use offscreen rendering.
* Let the examples resolve the Clearpath DD100 and NVIDIA Kaya assets, or set
  ``ISAACSIM_ASSET_ROOT`` to another asset root.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-examples:

Examples used
-------------

.. include:: _examples/mobile-robot-drive.txt

.. _isaacsim-libraries-tutorial-mobile-robot-drive-models:

Choose a drive model
--------------------

Both controllers accept a desired planar body velocity and return named wheel velocities. The
available motion and required geometry differ:

.. list-table::
   :header-rows: 1
   :widths: 24 30 46

   * - Model
     - Body command
     - Required geometry
   * - Differential drive
     - Forward speed and yaw rate.
     - Left and right wheel names, wheel radius, and wheel base.
   * - Holonomic drive
     - Forward speed, lateral speed, and yaw rate.
     - Wheel names, radii, positions, orientations, and roller angles.

If the base cannot translate sideways, use differential drive. If the wheel arrangement supports
independent forward, lateral, and yaw motion, use holonomic drive.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-command:

Represent the body command
--------------------------

The controllers use a named ``control_point`` site rather than a controller-specific tuple. This
keeps the command inside the same motion-generation state model used by other robot controllers.

Differential-drive command
^^^^^^^^^^^^^^^^^^^^^^^^^^

The differential-drive example places forward speed on the control point's X-axis and yaw rate
around its Z-axis:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/differential_drive/main.py
   :language: python
   :start-after: # [start-drive-command]
   :end-before: # [end-drive-command]
   :dedent: 4

A differential-drive base cannot command lateral velocity. For wheel radius :math:`r`, wheel base
:math:`L`, forward speed :math:`v`, and yaw rate :math:`\omega`, its wheel speeds are:

.. math::

   \omega_{\mathrm{left}} = \frac{2v - \omega L}{2r}

.. math::

   \omega_{\mathrm{right}} = \frac{2v + \omega L}{2r}

The DD100 command uses ``0.15 m/s`` and ``1.0 rad/s``. The positive yaw rate makes the right
wheel rotate faster than the left wheel, so the robot turns left.

Holonomic-drive command
^^^^^^^^^^^^^^^^^^^^^^^

The holonomic-drive example adds lateral speed on the control point's Y-axis:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/holonomic_drive/main.py
   :language: python
   :start-at: # The control-point velocities use the body frame:
   :end-before: # Configure the controller from the NVIDIA Kaya wheel geometry and joint names.
   :dedent: 4

``COMMAND`` stores ``(forward speed, lateral speed, yaw rate)``. The NVIDIA Kaya robot uses
``(0.20, 0.10, 0.50)``, with linear components in meters per second and the angular component in
radians per second.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-configure:

Configure the controllers
-------------------------

Configure a controller from the geometry of the same robot asset you simulate. Geometry and joint
order are part of the controller contract, not interchangeable tuning values.

Configure differential drive
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The DD100 asset defaults to ROS off. The example disables the bundled sensors and controls the
articulation at ``/dd100/Geometry/base_link/chassis_link``. The controller resolves
``front_left_wheel_joint`` and ``front_right_wheel_joint`` within the articulation's complete joint space:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/differential_drive/main.py
   :language: python
   :start-after: # [start-controller-configure]
   :end-before: # [end-controller-configure]
   :dedent: 4

The returned state associates each velocity with a wheel name. Before it applies the targets, the
example uses the controller's joint indices for the articulation setter, so it does not assume a fixed
asset joint order.

Configure holonomic drive
^^^^^^^^^^^^^^^^^^^^^^^^^

The holonomic-drive controller must also have each wheel position, orientation, radius, and roller
angle in the robot-base frame. Each geometry row must describe the wheel at the same index in
``WHEEL_JOINTS``:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/holonomic_drive/main.py
   :language: python
   :start-at: # Controller geometry authored in the versioned NVIDIA Kaya asset below.
   :end-before: _ASSET_ROOT =

Create the controller and apply its three wheel values with their articulation DOF indices:

.. literalinclude:: ../../../../../source/examples/series/motion_generation/holonomic_drive/main.py
   :language: python
   :start-at: # Configure the controller from the NVIDIA Kaya wheel geometry and joint names.
   :end-before: # Time zero publishes the initialized state;
   :dedent: 4

Both drive examples apply indexed velocity targets. DOFs outside the wheel command retain their
existing targets.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-simulate:

Apply and observe the commands
------------------------------

Both examples follow the same simulation boundary:

#. Apply controller output through ``Articulation`` from ``isaacsim.client.prims.physics`` over the
   finalized ``LocalContext``.
#. Yield from the ``PythonParticipant`` controller.
#. Let the physics participant advance OvPhysX and publish measured transforms.
#. After physics, run the OpenGL renderer. The viewer delivers completed images independently.

The renderer shows the robot's measured pose using the transforms that physics publishes
after each step. The examples set each participant's rate separately and pace interactive
runs at 60 Hz. Tests use the same schedule without waiting between steps.

Run the differential-drive example:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console
         :name: tutorial-motion-generation-differential-drive-installed

         isaacsim-cli run motion_generation.differential_drive

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash
               :name: tutorial-motion-generation-differential-drive-source

               ./isaacsim-cli.sh build motion_generation.differential_drive
               ./isaacsim-cli.sh run motion_generation.differential_drive

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build motion_generation.differential_drive
               .\isaacsim-cli.bat run motion_generation.differential_drive

.. image:: ../_static/videos/isim_7.0_base_tut_viewport_differential_drive.webp
   :alt: Clearpath DD100 driving forward while turning left along a curved path.
   :width: 800
   :align: center

Run the holonomic-drive example:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run motion_generation.holonomic_drive

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build motion_generation.holonomic_drive
               ./isaacsim-cli.sh run motion_generation.holonomic_drive

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build motion_generation.holonomic_drive
               .\isaacsim-cli.bat run motion_generation.holonomic_drive

The viewport shows NVIDIA Kaya driving in a circle while it rotates. The command is constant in the
robot's body frame, so the direction of travel turns with the robot. Close the viewer window to end
the interactive run.

.. image:: ../_static/videos/isim_7.0_base_tut_viewport_holonomic_drive.webp
   :alt: NVIDIA Kaya driving in a circle while rotating on a ground plane.
   :width: 800
   :align: center

.. _isaacsim-libraries-tutorial-mobile-robot-drive-verify:

Verify the workflow
-------------------

Run the tests for both examples:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test motion_generation.differential_drive
         isaacsim-cli test motion_generation.holonomic_drive

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test motion_generation.differential_drive
               ./isaacsim-cli.sh test motion_generation.holonomic_drive

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test motion_generation.differential_drive
               .\isaacsim-cli.bat test motion_generation.holonomic_drive

The differential-drive test checks the wheel targets against the controller equations and verifies that the
robot turns left without unexpected vertical motion. The holonomic-drive test compares measured wheel
velocities with their targets. Both tests check for planar motion and changes in the rendered frames.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-tradeoffs:

Tradeoffs
---------

* A differential-drive base is mechanically simple, but it must rotate before moving in a lateral
  direction.
* A holonomic-drive base follows arbitrary planar commands, but its controller depends on more asset
  geometry and accurate wheel ordering.
* Both examples issue a constant command. A navigation stack must update commands from localization,
  planning, and collision-avoidance feedback.

With the default forward speed, set ``YAW_RATE`` to zero to drive straight or to a negative value
to turn right. In the holonomic-drive example, change ``COMMAND`` to isolate lateral motion or
rotation. Run each example to observe the new motion.

Restore the original values before you run the tests again. The differential-drive test uses a
positive yaw rate to calculate the duration of a left turn. The holonomic-drive test requires at
least 0.05 m of planar displacement, so rotation alone can fail the test.

.. _isaacsim-libraries-tutorial-mobile-robot-drive-next:

Next steps
----------

* :doc:`Steer the MicroDuck <microduck-navigation>` with a walking policy and test the
  robot's control software in simulation.
* :doc:`Move a robot arm <manipulator-motion>` to compare a planned trajectory with motion
  that responds to a moving target.
