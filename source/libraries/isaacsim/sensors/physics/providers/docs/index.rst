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

.. _isaacsim-sensors-physics-providers:

==================================
isaacsim.sensors.physics.providers
==================================

The ``isaacsim.sensors.physics.providers`` module schedules measurements and gives each sensor
model a simulation context. Sensors such as the IMU read the body state they need through that
context. The module implements the OVSensors provider interface without linking to specific
sensors or models.

See :ref:`isaacsim-sensors-interfaces` for the shared interfaces,
:ref:`isaacsim-sensors-physics-sensor` for the ``Imu``, ``NoisyImu``, ``JointState``, and
``Contact`` sensor models, and :ref:`isaacsim-sensors-models` for the underlying calculations.

Provider design
===============

.. figure:: images/provider_design.svg
   :alt: OVSensors calls PhysicsProvider through the provider interface. A SensorModel creates
         a sensor. The IMU reads a RigidBody through the simulation context and uses ImuModel
         to calculate the measurement.
   :align: center
   :width: 100%

   How the provider schedules a sensor and how the IMU reads the physics engine.

The provider manages the clock, sample schedule, results and output mappings. It can step
different types of sensors together. Each ``SensorModel`` passed to ``makePhysicsProvider``
supports one applied schema. The provider claims all of these schemas.

OVSensors can select a provider by schema. The sensor participant always selects a provider
explicitly through ``isaac:sensor:provider`` on the RenderProduct. This lets two providers
support the same schema, for example for an ideal IMU and a noisy IMU.

When OVSensors selects a provider explicitly, it sends no schema. The provider reads the
schemas of the sensor's prims through the simulation context. It checks ``usd-schemas`` for
registered schemas and ``usd-metadata:apiSchemas`` for all authored names. A missing attribute
contributes no names.

Exactly one model's schema must apply to every prim. Otherwise the provider returns
``NOT_SUPPORTED`` and lists the prims' schemas and the provider's claims. OVSensors requests
the configuration at the snapshot ordinal for creation. The provider reads the current
schemas, so they must stay the same between publication and creation.

.. _isaacsim-sensors-physics-providers-observer:

Observer mode
=============

Physics advances the world. The sensors read its latest state during ``step`` on the stepping
thread. For example, the IMU uses the client ``RigidBody`` to read its pose and the context to
read motion data. A failed read affects only that sensor. Fetching a result later returns the
data from that sensor step.

The sensors read without a time and ignore the step's ordinal. To sample the state at a
physics publication, attach the :ref:`sensor participant <isaacsim-sensors-participant>`
reactively, immediately after physics in the same runtime. Physics publishes body transforms
to the stage and supplies velocities through the context.

With a remote context, the host server can supply the host engine's state when physics runs
in the server process. The remote participant must also run immediately after physics at the
same simulation time to sample that state.

At a fixed rate, the sensor can run at a different time from physics. These cases do not
raise an error.

* A sample between physics steps repeats the latest physics state.
* A sample before physics at the same time uses the previous physics step.
* If physics has advanced past the sample time, the sensor reads that later state.

Resets and world replacement
============================

The IMU keeps a ``RigidBody`` wrapper. Each read goes through the simulation data context.
The context creates its engine views again when the physics manager is initialized or invalidated.

* After a reset or a replaced world that keeps the body paths, reads follow the new world and
  nothing needs rebinding. The participant resets the history of every sensor when the activation
  epoch changes. The IMU keeps no history by default, so it is not affected.
* A body that is missing from the new world fails the read of its own sensor. That sensor reports an
  invalid sample for the step and recovers when the body returns. The other sensors are not
  affected.
* A world that changes which prims are sensors needs new sensors. The participant discovers its
  products at each activation, and creates and destroys their sensors to match.

Step, fetch, and result model
=============================

The provider calls each sensor's ``compute`` method when needed and queues the results.
If one sensor fails, only its result group fails. The step can still succeed.

* Before any sensor computes, an unknown sensor, invalid step duration or allocation failure
  leaves the state unchanged and queues no operation.
* If the provider runs out of memory after computation starts, the sensors may be ahead of
  the clock. The provider queues no operation and returns ``RESET_REQUIRED`` for this step and
  all later steps until ``reset`` succeeds. The sensor participant resets every provider in
  the OVSensors instance.

``fetch_result_set`` returns one group for each sensor in the step. A sensor with no sample
due returns a successful group with zero frames (a hold). A failed group returns
``OP_FAILED``, an error message and zero frames.

Each frame contains one output per sample tensor, with the tensor's name, such as
``SpecificForce``. If the sensor's invalid sample declares an output that the sample lacks,
the provider appends that output and marks it invalid. ``map_output`` returns the output's
CPU tensor. Mappings share the data and remain valid after ``release_result_set``.

No exception crosses the C interface. The provider limits error details to 1024 bytes because
OVSensors rejects the entire result set for longer messages. For exceptions that reach the
provider interface, allocation failures return ``OUT_OF_MEMORY`` and other exceptions return
``INTERNAL``, except when the step requires a reset as described above.

When a model's ``create`` method throws a standard exception other than ``std::bad_alloc``, the
provider returns ``OP_FAILED`` unless a ``StatusError`` specifies ``INVALID_ARGUMENT``. In that
case it returns ``INVALID_ARGUMENT``. A null sensor returns ``INTERNAL``.

Clock and sample times
======================

A sensor with a zero or unspecified rate samples every step. Otherwise, ``rate`` and ``start``
determine its sample times. A step covers the interval ``(previous end, end]``. The provider
counts a sample as due even if the step ends up to 100 ns early. It applies the same tolerance
at the clock origin and skips samples it counts as already due there.

If one or more samples are due, the sensor emits one frame with the step's end time and a
zero-width window. Otherwise, the step produces no frame (a hold). Sensors that need history
compute on every step, including holds. Other sensors compute only when a sample is due
(see ``needsEveryStep``). A sensor that misses a step restarts without its earlier history.

Clock precision
---------------

OVSensors passes reset times and step durations in seconds. The provider rounds the reset
time to the nearest nanosecond. It adds the step durations since reset with compensated
(Neumaier) summation and rounds the total to the nearest nanosecond. Adding that rounded
total to the reset time gives the end of the step. This avoids accumulating rounding errors
from individual steps.

The sensor's ``compute`` method receives the difference between consecutive clock readings.
At 120 Hz, a step lasts 8,333,333 or 8,333,334 ns. A step shorter than half a nanosecond can
have a measured duration of zero. The provider returns frame times to OVSensors in seconds.

Rounding the reset time introduces up to half a nanosecond of error. Over long runs, the
precision of the sum in seconds decreases to about 1 ns after 50 days at 60 Hz and 4 ns
after a year. If a step or reset would exceed the range of signed 64-bit nanoseconds
(about 292 years), the provider returns ``OP_FAILED`` before any sensor computes.

.. toctree::
   :maxdepth: 1

   api_cpp
   development
