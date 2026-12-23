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

.. _isaacsim-sensors-physics-sensor:

===============================
isaacsim.sensors.physics.sensor
===============================

Use ``isaacsim.sensors.physics.sensor`` to simulate an IMU, a noisy IMU, a joint state sensor, or
a contact sensor. Each model (``Imu``, ``NoisyImu``, ``JointState``, or ``Contact``) implements
the :ref:`SensorModel interface <isaacsim-sensors-interfaces>` for one applied schema. It creates
sensors for prims with that schema and uses :ref:`measurement models <isaacsim-sensors-models>`
such as ``ImuModel``, ``NoisyImuModel``, and the contact model to calculate readings.

The sensors read bodies, articulations, and contacts through the ``RigidBody``, ``Articulation``,
and ``RigidContact`` client APIs. Your simulation data context must supply the state each sensor
needs. For example, an IMU requires rigid-body acceleration.

Call ``makePhysicsProvider`` (``make_physics_provider`` in Python) to create a :ref:`physics
provider <isaacsim-sensors-physics-providers>` for a :ref:`sensor participant
<isaacsim-sensors-participant>`. Pass your own models or use the defaults from ``defaultModels``.
The default models, ``Imu()``, ``JointState()``, and ``Contact()``, work with any provider.

The sensors report SI units, the units of every simulation stage
(:ref:`isaacsim-libraries-conventions-stages`) and of the physics engines: m/s\ :sup:`2` and rad/s
for the IMU, and meters, newtons and newton-meters for the joint state and contact sensors.

There is no raycast sensor model. ``RaycastSensor`` of ``isaacsim.client.prims`` authors
``IsaacRaycastSensor`` prims and their ``PointCloud`` outputs, but no provider serves them, so their
RenderVars are never written.

Run IMUs in a simulation
========================

Define each IMU with ``ImuSensor.define`` in ``isaacsim.client.prims.sensors.physics``. This call
creates the ``IsaacImuSensor`` prim, a RenderProduct, and one RenderVar for each output that the
product selects. Then create a physics provider for each sensor model with
``make_physics_provider``, hand the providers to a sensor participant with ``make_participant`` of
:ref:`isaacsim-sensors-participant`, and attach the participant after physics, triggered by it. Here
an ideal and a noisy IMU provider share the participant, and each IMU names its provider with
``isaac:sensor:provider``:

.. literalinclude:: snippets/imu.py
   :language: python
   :start-after: # [start-participant]
   :end-before: # [end-participant]
   :dedent: 4

.. literalinclude:: snippets/imu.py
   :language: python
   :start-after: # [start-attach]
   :end-before: # [end-attach]
   :dedent: 4

* Each quantity that a sensor measures is an output of its own, named after it, such as
  ``SpecificForce``: a RenderVar whose ``sourceName`` names it publishes it, as a renderer's
  ``LdrColor`` RenderVar does. ``ImuSensor.define`` and the other ``define`` methods author a
  RenderVar for each default output, and take the outputs to select in ``outputs``. A joint state
  sensor publishes ``Positions``, ``Velocities`` and ``Efforts`` with one value for each degree of
  freedom of the articulation, whatever their number. One physics provider serves all three kinds.
* ``make_physics_provider`` takes the sensor models in ``models``: ``Imu``, ``NoisyImu``,
  ``JointState`` and ``Contact``, at most one for each schema. Without ``models``, it serves
  ``[Imu(), JointState(), Contact()]``. The noise settings and ``gravity`` are arguments of the
  models, not of the prim, and each model reads them back as properties. By default, the IMUs read
  gravity from the context's one ``PhysicsScene``. The Python models claim their default schemas;
  a model of another applied schema is C++ only, through the ``schema`` argument of the C++
  constructors. The provider reads through the context of the
  participant that runs it, and takes its token as its name, unless ``context`` and ``name`` give
  others.
* The provider that a product's ``isaac:sensor:provider`` token names serves it with the model
  whose schema its prim applies (see :ref:`isaacsim-sensors-participant-api-python`). The physics
  sensors' ``define`` methods author ``PROVIDER_TOKEN``, ``"physics"``, by default, so key a
  participant's one physics provider by ``PROVIDER_TOKEN``. When two providers of a participant
  claim the same schema, as the ideal and the noisy IMU providers do, give each its own token and
  pass it as ``provider`` to the sensor's ``define``.

To read a sample, read the current frame of the output's RenderVar with ``read_output_frames`` of
:ref:`isaacsim-sensors-outputs`, which reads the frame's metadata and values from one simulation
state. Check ``valid`` first:

.. literalinclude:: snippets/imu.py
   :language: python
   :start-after: # [start-read]
   :end-before: # [end-read]
   :dedent: 4

For when the participant runs relative to physics, see the execution order in
:ref:`isaacsim-sensors-participant`.

Read rigid bodies
=================

A sensor reads a rigid body through the client ``RigidBody`` (``isaacsim.client.prims``) over a
simulation data context. The IMU sensor does this itself, and it keeps these steps private:

* The context resolves the parent rigid body. A context without stage hierarchy takes the parent
  from the path of the IMU prim.
* At creation the sensor reads the parent's acceleration. At each sample it requests the current
  world pose, linear and angular velocities, and acceleration through the same context: the pose
  on its own, and the velocities and acceleration in one batch, converted as ``RigidBody`` converts
  them. A remote context whose host serves the batch as one table makes two calls to the host per
  sample; one that reads a refused table column by column makes more.
* It reads the gravity of the scene when it is not given one.

A sensor for another type can use ``RigidBody`` in the same way.

IMU sensors
===========

The ``Imu`` model creates ideal IMU sensors, and the ``NoisyImu`` model creates noisy IMU sensors,
with the measurement models ``ImuModel`` and ``NoisyImuModel`` of :ref:`isaacsim-sensors-models`.
The IMU follows the ``IsaacImuSensor`` contract of ``isaacsim.client``. It produces four outputs on
every sample, each one tensor named after the output.

.. list-table::
   :header-rows: 1
   :widths: 24 18 14 44

   * - Output
     - Type and shape
     - Unit
     - Content
   * - ``SpecificForce``
     - float64, ``(3,)``
     - m/s\ :sup:`2`
     - The acceleration less gravity, ``a - g``, in the body frame.
   * - ``AngularVelocity``
     - float64, ``(3,)``
     - rad/s
     - The angular velocity in the body frame.
   * - ``Orientation``
     - float64, ``(4,)``
     - None
     - The body-to-world rotation as a unit quaternion in ``(x, y, z, w)`` order, as
       ``isaacsim.common.math`` and the physics engines give it.
   * - ``CoordinateAcceleration``
     - float64, ``(3,)``
     - m/s\ :sup:`2`
     - The acceleration ``a`` in the body frame, with no gravity subtracted.

Here ``a`` is the linear acceleration that the physics engine reports, which includes gravity, and
``g`` is the world gravity vector. A body at rest reads +g upward, and a free-falling body reads
zero. An IMU prim whose local transform offsets, rotates or mirrors it from its rigid body is
refused when the sensor is created with ``INVALID_ARGUMENT``, because the sensor reports in the body
frame. A positive scale is allowed.

Filter widths
-------------

The IMU averages each output over a rolling window of its latest samples, with ``ImuFilter``. The
prim sets the window widths with ``linearAccelerationFilterWidth``, ``angularVelocityFilterWidth``,
and ``orientationFilterWidth``. Each width is a positive count that the sensor reads when it is
created. A width that the prim does not author is 1, which averages nothing. With a width above 1
the sensor has history, so a reset forgets it.

A frame rate of ``(0, 1)``, the default of the sensor schema, is the cadence of the provider: the
sensor samples on every step.

Noisy IMU
---------

``NoisyImu`` creates IMUs that add zero-mean Gaussian noise to the linear
accelerations and to ``AngularVelocity``. ``ImuNoise`` sets the standard deviation of each and a
seed. The noise is not authored in USD: the prim is an ordinary ``IsaacImuSensor``, and the
configuration of the provider picks the model. The generator of each sensor uses the seed and the
path of the prim. The IMU adds the noise first and averages after, as the filter of an IMU does.

A provider claims a schema once. Pass ``NoisyImu`` in place of ``Imu``; both claim
``g_kImuSchema``. To serve ideal and noisy IMUs in one participant, give each model its own
provider, as in the example above.

Engines that report accelerations
---------------------------------

The IMU reads rigid-body accelerations from its context. ovphysx does. Newton does only with the
MuJoCo-Warp solver. With another solver, creating the IMU fails with a message that says so.

Joint state sensors
===================

The ``JointState`` model creates joint state sensors, which claim the ``IsaacJointStateSensorAPI``
schema (``g_kJointStateSchema``). The parent of a sensor prim is the articulation root that it
reads, in the same way that the parent of an IMU prim is its rigid body. The sensor reads the
articulation through the client ``Articulation`` over a simulation data context. The context must
supply the joint state of the parent articulation for at least one degree of freedom (DOF). Creating
a sensor reports ``INVALID_ARGUMENT`` for a prim with no parent.

It has three outputs, each one float64 tensor of its name, shaped ``(D,)`` for the D DOFs of the
articulation in articulation order:

``Positions``
   Radians for a revolute DOF, meters for a prismatic DOF.

``Velocities``
   Radians per second, or meters per second.

``Efforts``
   The applied effort, in newton-meters for a revolute DOF and newtons for a prismatic DOF: the
   engine's projected joint forces
   (``get_dof_projected_joint_forces()``), not the commanded ``get_dof_efforts()``. Invalid where
   the engine does not serve them.

The sample does not carry the names or the types of the DOFs. The sensor keeps no history, and it reads
the engine only when a sample is due. A joint state with a wrong element count or a non-finite value
fails the sensor for that step.

ovphysx reports the projected joint forces; Newton only with
``NewtonConfig.solver_outputs.link_incoming_joint_force`` set to ``True``. Otherwise, the sensor
still reports ``Positions`` and ``Velocities``, ``Efforts`` is invalid on every frame, and creating
the sensor logs a warning that says how to enable it.

Contact sensors
===============

The ``Contact`` model creates contact sensors, which claim the ``IsaacContactSensorAPI`` schema
(``g_kContactSchema``). The parent of a sensor prim is the rigid body that it reads. The sensor
reads the net contact force on the body through the client ``RigidContact``, so it works with every
engine that reports contacts. Creating a sensor reads the body's contacts once, so the physics
engine must be running and reporting them: create the sensors after the engine starts. Creating
fails if the engine does not report the body's contacts, and it reports ``INVALID_ARGUMENT`` for a
prim with no parent. On PhysX the body needs the ``PhysxContactReportAPI`` schema, which the model
does not apply, and a body that is asleep reports no contacts.

It has two outputs, each one float64 tensor of its name, shaped ``(1,)``:

``ForceMagnitude``
   The length of the net contact force on the body, clamped to the maximum of the prim's
   ``threshold``, in newtons, which the engine reports. It is 0 below the minimum.

``InContact``
   1.0 when the body is in contact with a force that reaches the minimum of ``threshold``, and 0.0
   otherwise. It has no unit.

``threshold`` defaults to ``(0.01, 100000)``, and an invalid one is refused with
``INVALID_ARGUMENT``. With a ``radius`` above 0, only the contacts within that distance of the
sensor prim count: the force is the length of the sum of ``force * normal`` over the contact records
whose points are closer than the radius to the prim, which is at the body's position plus its local
translation, scaled by the body's scale and turned by its orientation, in the units that the engine
reports. A ``radius`` of 0 or less, as the default of -1, counts all contacts, and one that is not
finite is refused with ``INVALID_ARGUMENT``, as is a ``threshold`` or ``radius`` that is not a
number. The force of a sensor with a radius is the normal force, which leaves out friction. Without
a radius it is the engine's net contact force, which includes friction, so a sliding body can read a
larger force without a radius than with a very large one. The sensor keeps no history, and it reads
the engine only when a sample is due.

Select ``Contacts`` to get a float64 tensor of shape ``(N, C, 3)``. Each of the N rows
represents one contact, regardless of the force threshold. A positive radius includes
only contacts closer than that distance to the sensor prim. A radius of zero or less
includes all contacts on the body. A body with no contacts has no rows. The sensor
does not identify the other bodies.

Each row has one three-component vector for each of the C channels, in the order specified
by the ``Contacts`` RenderVar.

* ``Position`` gives the contact point in world coordinates, in meters.
* ``Normal`` is the unit normal in the direction of the force on the body.
* ``Impulse`` is the recorded force multiplied by the normal and the step duration in
  seconds. Its unit is the newton-second.

The step duration is the time since the sensor participant last ran. Contact records cover
only the last physics step. Run the participant at the physics rate, even if the sensor
samples less often. If the body exceeds the engine's contact record limit, the sensor
warns you. The missing records affect both ``Contacts`` and force calculations with a radius.

The sensor reads only the product's first group of RenderVars at creation. All RenderVars
that select ``Contacts`` must list the same channels, each once. An empty list selects all
three. An unknown or repeated channel causes ``INVALID_ARGUMENT``. If the sensor cannot read
the product, it issues a warning and publishes no ``Contacts``. If the product does not
select ``Contacts``, the sensor skips reading contact records.

Test helpers
============

The mock engine context ``MockSimulationData`` and the warmup sensor are test-only headers in
``source/libraries/isaacsim/sensors/integration/tests/include``. The module does not install them.

.. toctree::
   :maxdepth: 1

   api_cpp
