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

.. _isaacsim-sensors-models:

=======================
isaacsim.sensors.models
=======================

Use ``isaacsim-sensors-models`` to calculate sensor readings from arrays. The C++ library
(``isaacsim::sensors::models``) includes ideal and noisy IMU models, an IMU filter, contact
records and readings, and helpers for rigid-body state and noise.

The Python module ``isaacsim.sensors.models`` exposes the same C++ implementations through Warp
arrays. You can use the ideal IMU (``ImuModel``), joint state samples (``JointStateSample`` and
its ``is_usable`` method), and the contact model (``ContactModel``, ``ContactRecords``, and
``ContactThreshold``).

The Python bindings accept CPU or CUDA arrays. ``ImuModel`` returns arrays on the input device.
``ContactModel.contacts_tensor`` always returns a CPU array. With a radius,
``ContactModel.select`` also returns a CPU array. Without a radius, it returns the original
records.

The models operate on ``common::array::Array`` with ``isaacsim.common.array`` and
``isaacsim.common.math``. They require no physics engine, simulation data context, OVSensors
headers, sensor implementation, or ``SensorModel`` interface. The ``Imu``, ``NoisyImu``,
``JointState``, and ``Contact`` models in :ref:`isaacsim-sensors-physics-sensor` adapt these
calculations to the ``SensorModel`` interface.

Rigid-body state
================

``RigidBodyState`` is what a model measures: the orientation, the linear velocity, the angular
velocity, and the linear acceleration of a rigid body. Each member is a float64 ``Array``, shaped
``(3,)`` for a vector and ``(4,)`` for a quaternion, on the device that the caller chooses: the
ideal IMU takes a state on the CPU or CUDA, and the noisy IMU a state on the CPU only. The
orientation is ``(x, y, z, w)``, as a physics engine reports it. ``vec3()`` and ``quat()`` build
the arrays. ``isUsable()`` rejects a state with a value that is not finite or with a zero
orientation. ``specificForce()`` gives the acceleration less gravity.

Ideal IMU
=========

``ImuModel`` measures a ``RigidBodyState`` and returns an ``ImuSample``, with four values:

.. list-table::
   :header-rows: 1
   :widths: 24 18 14 44

   * - Value
     - Type and shape
     - Unit
     - Content
   * - ``specificForce``
     - float64, ``(3,)``
     - m/s\ :sup:`2`
     - The acceleration less gravity, ``a - g``, in the body frame.
   * - ``angularVelocity``
     - float64, ``(3,)``
     - rad/s
     - The angular velocity in the body frame.
   * - ``orientation``
     - float64, ``(4,)``
     - None
     - The body-to-world rotation as a unit quaternion in ``(x, y, z, w)`` order, as
       ``isaacsim.common.math`` and the physics engines give it.
   * - ``coordinateAcceleration``
     - float64, ``(3,)``
     - m/s\ :sup:`2`
     - The acceleration ``a`` in the body frame, with no gravity subtracted.

Here ``a`` is the linear acceleration that the physics engine reports, which includes gravity, and
``g`` is the world gravity vector. A body at rest reads +g upward, and a free-falling body reads
zero. The model is ideal: it has no bias and no latency, and it is at the origin of its rigid body.

In Python, ``ImuModel.measure`` takes the members of the state as Warp arrays and returns an
``ImuSample`` on their device:

.. literalinclude:: snippets/imu.py
   :language: python
   :start-after: # [start-imu]
   :end-before: # [end-imu]

Noisy IMU
=========

``NoisyImuModel`` is the ideal IMU plus zero-mean Gaussian noise on the linear accelerations and on
``angularVelocity``. ``ImuNoise`` sets the standard deviation of each and a seed. ``GaussianNoise``
repeats for a seed, and ``sensorSeed()`` mixes the path of a prim into the seed, so each sensor has
its own sequence. A standard deviation must be zero or a positive finite number. The noise is drawn
on the CPU, so the state and the gravity must be on the CPU: ``measure()`` refuses a state on
another device, even with zero standard deviations.

IMU filter
==========

``ImuFilter`` averages the samples of an IMU over windows of its latest samples. ``ImuFilterWidths``
gives a window width for each group of values: the linear accelerations, the angular velocity, and
the orientation. A width of 1 averages nothing. Until a window holds its width in samples, the filter
averages the samples that it has. It averages an orientation as a quaternion in the hemisphere of
the newest sample and normalizes the result. The filter has history, so ``reset()`` forgets it.

The noisy model is also the pattern for a model of your own: a model with a ``measure()`` on a
``RigidBodyState``. The sensor that adapts it to an engine is in :ref:`isaacsim-sensors-physics-sensor`.

Contact model
=============

``ContactRecords`` holds the contact records of one body: the force magnitude, the world-frame point
and the unit normal of each contact, as float64 arrays shaped ``(C,)`` and ``(C, 3)``. A
``ContactModel`` applies the ``ContactThreshold`` and the radius of a contact sensor to them.
``select()`` keeps the records closer than the radius to the sensor, ``measure()`` clamps the
length of the net force to the threshold and says whether it is a contact, and ``contactsTensor()``
(Python ``contacts_tensor``) reports the ``ContactChannel`` values of each record, with the step
length in integer nanoseconds. ``isValidThreshold()`` (Python ``is_valid_threshold``) checks a
threshold. The model keeps no state and builds its results on the CPU.

.. literalinclude:: snippets/contact.py
   :language: python
   :start-after: # [start-contact]
   :end-before: # [end-contact]

Joint state
===========

``JointStateSample`` is the state of the degrees of freedom of one articulation at one sample: the
positions, the velocities and, where the engine serves them, the efforts, each shaped ``(D,)`` in
articulation order and in SI units. ``isUsable()`` (Python ``is_usable``) checks that each member
holds one finite value for each DOF, as the joint state sensor does before it reads a sample.

.. literalinclude:: snippets/joint_state.py
   :language: python
   :start-after: # [start-joint-state]
   :end-before: # [end-joint-state]

.. toctree::
   :maxdepth: 1

   api_cpp
