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

.. _isaacsim-libraries-tutorial-physics-sensor-readings:

Derive sensor readings from physics state
=========================================

Use ``isaacsim.sensors.models`` to calculate two sensor readings from physics data.

* An ideal inertial measurement unit (IMU) reports orientation, angular velocity, and
  specific force.
* A joint state sample records the position, velocity, and measured effort for each degree
  of freedom (DOF) in an articulation.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-objectives:

Learning objectives
-------------------

After you complete this tutorial, you can:

* Read rigid-body and articulation state through ``RigidBody`` and ``Articulation`` from
  ``isaacsim.client.prims.physics`` with a finalized ``LocalContext``.
* Measure orientation, angular velocity, and specific force with ``ImuModel``.
* Collect joint state in ``JointStateSample`` and check it with its ``is_usable()``.
* Distinguish measured joint effort from commanded actuation.
* Stamp readings with the simulated clock of the orchestration ``Simulation``.
* Pass Warp arrays to the same C++ models that the built-in IMU and joint state sensors use.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-prerequisites:

Prerequisites
-------------

* For CLI commands, install :ref:`isaacsim-cli <isaacsim-libraries-cli>`. Run from the
  same workspace directory throughout this tutorial.
* For source commands, :ref:`build the libraries <isaacsim-libraries-build-libraries>`. Run from the
  repository root.
* The :ref:`Read Joint State from an Articulation <isaacsim-libraries-example-physics_sensors.joint_state_sensor>`
  example resolves the SimpleArticulation asset. Set ``ISAACSIM_ASSET_ROOT`` to use another asset root.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-examples:

Examples used
-------------

.. include:: _examples/physics-sensor-readings.txt

.. _isaacsim-libraries-tutorial-physics-sensor-readings-boundary:

Separate state acquisition from sensor interpretation
-----------------------------------------------------

Both examples read measured state after scheduled physics activations:

#. A ``Simulation`` advances an OvPhysX physics participant by a fixed time step.
#. ``RigidBody`` or ``Articulation`` with a finalized ``LocalContext``
   reads measured state from the active simulation.
#. A measurement model from ``isaacsim.sensors.models`` turns that state into a reading.
#. The reading uses simulation time rather than a count of completed steps.

The models take Warp arrays and read no stage or physics engine, so you can also call them with
recorded or synthetic state. Their own tests cover the math; the joint-state example test checks that
reports use current getter values, articulation order, and the correct units.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-imu:

Measure the IMU with the ideal model
------------------------------------

Author the body
^^^^^^^^^^^^^^^

The IMU example authors a rigid cube above a ground plane. The physics scene uses default Earth
gravity, which matches the gravity vector used by the model:

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/imu_sensor/main.py
   :language: python
   :start-at: def _author_stage
   :end-before: def _float64

The ideal IMU sits at the origin of the body and has the axes of the body, so the example needs no
separate sensor prim.

Read the body state and measure it
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``RigidBody`` reports the body's world orientation, angular velocity, and linear acceleration after
each physics step. The example passes them to ``ImuModel.measure()`` as float64 Warp arrays:

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/imu_sensor/main.py
   :language: python
   :start-at: def _measure
   :end-before: def _format_vector

The engine's acceleration includes gravity, and the model subtracts the gravity vector that you give
it. During free fall, specific force is near zero even though coordinate acceleration is gravity. At
rest on the ground, the accelerometer reports approximately one gravity along sensor Z. The model
returns every vector in the body frame and the orientation in ``(x, y, z, w)`` order, the order that
it takes.

Sample at simulation time
^^^^^^^^^^^^^^^^^^^^^^^^^

The control participant samples the IMU twice, once in free fall and once at rest. It uses its
activation time in nanoseconds to report the simulation time in seconds.

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/imu_sensor/main.py
   :language: python
   :start-at: def _run(
   :end-before: def main

The model keeps no state, so each sample depends only on the body state of one step. The built-in
IMU sensor adds a rolling-average filter and optional noise on top of the same model.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-joints:

Read joint state into a joint state sample
------------------------------------------

Open and identify the articulation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The example references the default prim of the SimpleArticulation asset, which contains one
revolute DOF and one prismatic DOF. It authors a physics scene with the asset's solver settings
and default Earth gravity.

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/joint_state_sensor/main.py
   :language: python
   :start-at: def _author_stage
   :end-before: def _run

A joint can have more than one free axis, so physics APIs and readings count DOFs rather than joint
prims. This asset has one DOF per joint, so the two counts are equal only for this example.

Label each DOF
^^^^^^^^^^^^^^

The articulation reports DOF names in the same order as its state arrays. SimpleArticulation
has two known joints, so the example maps each name to its type and units:

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/joint_state_sensor/main.py
   :language: python
   :start-at: DOF_UNITS = {
   :end-before: def _read_joint_state

This mapping is specific to the asset. For another robot, read rotational or translational types
from its metadata and use the articulation's DOF order.

Read the joint state
^^^^^^^^^^^^^^^^^^^^

Read one position, velocity, and measured effort for each DOF in articulation order, collect them in
``JointStateSample``, and reject a sample that its ``is_usable()`` refuses, as the built-in joint state
sensor does:

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/joint_state_sensor/main.py
   :language: python
   :start-at: def _read_joint_state
   :end-before: def _report

``get_dof_projected_joint_forces()`` returns the applied effort, which includes the force of a drive
and which the built-in joint state sensor reports as ``Efforts``. ``get_dof_efforts()`` returns only
the commanded feed-forward effort.

Drive and observe the joints
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The asset starts with position drives. Set stiffness to zero. Keep damping. Apply velocity targets.
Then read the moving and stopped states:

.. literalinclude:: ../../../../../source/examples/series/physics_sensors/joint_state_sensor/main.py
   :language: python
   :start-at: robot.set_dof_gains
   :end-before: LOGGER.report(f"Joint state
   :dedent: 4

Rotational values use radians, and translational values use meters. Efforts are in newton-meters
for a revolute joint and newtons for a prismatic one. All values are SI, because every simulation
stage is in meters and kilograms (:ref:`isaacsim-libraries-conventions-stages`).

.. _isaacsim-libraries-tutorial-physics-sensor-readings-run:

Run the examples
----------------

Run the falling-body IMU workflow:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console
         :name: tutorial-physics-sensors-imu-sensor-installed

         isaacsim-cli run physics_sensors.imu_sensor

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash
               :name: tutorial-physics-sensors-imu-sensor-source

               ./isaacsim-cli.sh build physics_sensors.imu_sensor
               ./isaacsim-cli.sh run physics_sensors.imu_sensor

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build physics_sensors.imu_sensor
               .\isaacsim-cli.bat run physics_sensors.imu_sensor

Compare the two readings. In free fall, the sensor rotates about Z at roughly 3 rad/s
and reports almost zero specific force. At rest, the angular velocity is near zero
and the Z component of specific force is about 9.81 m/s².

Run the articulation workflow:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli run physics_sensors.joint_state_sensor

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh build physics_sensors.joint_state_sensor
               ./isaacsim-cli.sh run physics_sensors.joint_state_sensor

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat build physics_sensors.joint_state_sensor
               .\isaacsim-cli.bat run physics_sensors.joint_state_sensor

The output compares the moving articulation with the state after its slider reaches the joint limit.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-verify:

Verify the workflows
--------------------

Run the tests for both examples:

.. tab-set::
   :sync-group: example-workflow

   .. tab-item:: Isaac Sim CLI
      :sync: cli

      .. code-block:: console

         isaacsim-cli test physics_sensors.imu_sensor
         isaacsim-cli test physics_sensors.joint_state_sensor

   .. tab-item:: Source checkout
      :sync: source

      .. tab-set::
         :sync-group: example-platform

         .. tab-item:: Linux
            :sync: linux

            .. code-block:: bash

               ./isaacsim-cli.sh test physics_sensors.imu_sensor
               ./isaacsim-cli.sh test physics_sensors.joint_state_sensor

         .. tab-item:: Windows
            :sync: windows

            .. code-block:: powershell

               .\isaacsim-cli.bat test physics_sensors.imu_sensor
               .\isaacsim-cli.bat test physics_sensors.joint_state_sensor

The runner executes each simulation and each example's test. The IMU test runs the simulation and
checks that the specific force reads zero in free fall and 9.81 m/s\ :sup:`2` upward at rest. The
joint-state test checks getter values, measured effort, joint order, units, and that a non-finite
state is rejected. The simulations print free-fall, resting, moving, and stopped readings. The
models' own tests in ``isaacsim.sensors.models`` cover the IMU and joint state math.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-tradeoffs:

Tradeoffs
---------

Physics-derived readings give deterministic ground truth. The ideal IMU model has no bias, noise,
quantization, latency, or saturation, and it sits at the origin of its body. The built-in IMU sensor
adds a rolling-average filter and Gaussian noise on top of the same model; use it when you need
those effects.

Change ``INITIAL_ANGULAR_VELOCITY`` to rotate around X or Y and observe the angular velocity in the
body frame. For the joint-state workflow, increase ``SPIN_RATE``. Then observe the change in measured
constraint force on the slider. Restore the original spin before rerunning the IMU test. Its
resting-force check assumes that the cube lands with its Z axis pointing up.

.. _isaacsim-libraries-tutorial-physics-sensor-readings-next:

Next steps
----------

* Try the :ref:`scheduled IMU example <isaacsim-libraries-example-sensors.imu_simulation>`
  to see what an IMU measures when it samples faster or slower than physics runs.
* Compare commanded and measured motion on a :doc:`mobile base <mobile-robot-drive>`
  or a :doc:`robot arm <manipulator-motion>`.
