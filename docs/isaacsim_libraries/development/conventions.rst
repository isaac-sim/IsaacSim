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

.. _isaacsim-libraries-conventions:

===========
Conventions
===========

The libraries use one set of units, axes, and orders in their public APIs and in the stages that
they simulate. Use these conventions when you author a scene, call an API, or add an API.

.. list-table::
   :header-rows: 1
   :widths: 25 45 30

   * - Quantity
     - Convention
     - Checked by code
   * - Length
     - Meters. Stages author ``metersPerUnit = 1``.
     - Stage metadata only
   * - Mass
     - Kilograms. Stages author ``kilogramsPerUnit = 1``.
     - Stage metadata only
   * - Up axis
     - +Z. Stages author ``upAxis = "Z"``.
     - Stage metadata only
   * - Simulation time
     - Integer nanoseconds.
     - No
   * - Wall-clock durations
     - Floating-point seconds in Python. ``std::chrono`` durations in C++.
     - No
   * - Quaternions
     - ``(x, y, z, w)`` order.
     - No
   * - Rates
     - ``RationalRate``.
     - No

Code checks only the stage metadata. The other rows are API rules, and
:ref:`isaacsim-libraries-conventions-exceptions` lists the APIs that do not obey them yet.

.. _isaacsim-libraries-conventions-stages:

Simulation stages
=================

A simulation stage is the OVStage stage that a simulation runs on. Its own metadata must set the up
axis and the units:

.. code-block:: usda

   #usda 1.0
   (
       upAxis = "Z"
       metersPerUnit = 1
       kilogramsPerUnit = 1
   )

These calls check the metadata:

* ``UsdContext`` with the OVStage backend (:ref:`isaacsim.context.usd <isaacsim-context-usd>`), when
  ``create`` opens a file or parses serialized USD, and when ``attach`` wraps an open stage.
* ``LocalContext.finalize`` and ``RemoteContext.finalize``, which load the authored stage through
  the same ``create``, and ``make_local_context(stage_id, Backend.OVSTAGE)`` and
  ``make_remote_context(connection, simulation_id, stage_id, Backend.OVSTAGE)``, which use
  ``attach``.
* ``makeSimulation`` (Python ``make_simulation``), when a simulation takes a stage, also a stage
  that native code made directly with OVStage.

The check works as follows:

* Each unit must be within ``1e-6`` of 1.
* A field that the stage does not author has its USD fallback. An unauthored ``upAxis`` is Y-up and
  an unauthored ``metersPerUnit`` is centimeters, so they fail the check. An unauthored
  ``kilogramsPerUnit`` is 1 kilogram, so it passes.
* A field that the stage holds, but not as one token for the up axis or one number for a unit, is
  unreadable and fails the check.
* A stage that fails the check is refused with ``INVALID_ARGUMENT``, and an error is logged. The
  message gives the values that the stage has, the values that are necessary, and the metadata to
  author. The context stays as it was before the call: a ``LocalContext`` or ``RemoteContext`` stays
  in its authoring phase, and you can correct the stage and call ``finalize`` again.
* Only the stage's own metadata is checked, as USD reads it from the root layer and the session
  layer. USD does not apply the metadata of sublayers, references, and payloads to the stage, so
  the check does not read it, also when ``finalize`` merges the sublayers of the authored stage.
  Values in a layer that was authored for other units or another up axis are not converted. Convert
  such an asset before you add it to a simulation stage.
* An OVStage stage holds the metadata on its root prim, in the ``usd-metadata:upAxis``,
  ``usd-metadata:metersPerUnit``, and ``usd-metadata:kilogramsPerUnit`` attributes.
  ``make_usd_context(Backend.OVSTAGE).create()`` without a source makes an empty stage with these
  attributes, as ``createSimulationStage()`` (``isaacsim/usd/ovstage/StageConvention.hpp``) does in
  C++. A stage from the C++ ``createStage()`` has none of them, and a simulation refuses it.
* Only the calls above and the stage parameter setters check the metadata. Do not change it after
  the stage is created: a write of the ``usd-metadata:`` attributes is not checked.

An empty ``create`` authors the convention on both backends. The ``"up-axis"``,
``"meters-per-unit"``, and ``"kilograms-per-unit"`` stage parameters of ``UsdContext``, and the
``isaacsim.client.stage`` setters that use them, accept only ``"Z"`` and ``1``. A unit is compared
as it is stored, in single precision. The OpenUSD backend opens a stage with other metadata, so that
you can inspect or convert it. Such a stage cannot become a simulation stage.

.. _isaacsim-libraries-conventions-time:

Time
====

Values on the simulation timeline are integer nanoseconds. These include simulation time, the
durations of ``step``, the targets of ``step_to`` and ``run_until``, data and frame times,
participant activations, and latencies. A name does not need an ``_ns`` suffix, because nanoseconds
are the default unit.

In C++, a time on the simulation timeline is an ``isaacsim::common::interfaces::Timestamp``, an
``int64_t`` count of nanoseconds, and a duration is an ``interfaces::Duration``
(``std::chrono::nanoseconds``).

Values on the wall clock are floating-point seconds in Python. These include timeouts, waits,
leases, and poll intervals. C++ APIs take them as ``std::chrono`` durations.

.. _isaacsim-libraries-conventions-quaternions:

Quaternions
===========

Quaternions are in ``(x, y, z, w)`` order, the default of ``isaacsim.common.math``
(``rotation_format="xyzw"``). This includes poses, transforms, and the physics tensors. USD text
files write a quaternion literal with ``w`` first. The USD libraries convert it.

.. _isaacsim-libraries-conventions-rates:

Rates
=====

Rates are ``RationalRate`` values: a frequency in hertz as a fraction of two integers. For example,
``RationalRate(60)`` is 60 Hz and ``RationalRate(30000, 1001)`` is the NTSC frame rate. A fraction
keeps periods exact in integer nanoseconds. A sensor's frame rate is a ``RationalRate``, or None for
the provider's own cadence.

.. _isaacsim-libraries-conventions-exceptions:

Known exceptions
================

These APIs do not obey the conventions yet. Until their migration is complete, use the unit or order
that the table gives.

.. list-table::
   :header-rows: 1
   :widths: 40 30 30

   * - API
     - Library
     - Value now
   * - ``PhysicsManager.setup(delta_time)``, ``get_simulated_time``, and the ``simulate`` calls
     - ``isaacsim.physics.manager``
     - Floating-point seconds
   * - ``PhysicsScene.set_delta_times`` and ``get_delta_times``
     - ``isaacsim.client.prims``
     - Floating-point seconds
   * - ``UsdAnimationConfig.start_time_seconds``
     - ``isaacsim.usd.ovstage``
     - Floating-point seconds
   * - ``PhysicsTiming.physics_dt`` and trajectory durations
     - ``isaacsim.robot_motion``
     - Floating-point seconds
   * - ``NewtonStage.step(dt)``
     - ``isaacsim.physics_engines.newton``
     - Floating-point seconds
   * - C++ ``LiveManipulation(backend, leaseSeconds, clock)``, the monotonic clocks of
       ``LiveManipulation``, ``PropertyInspection``, and ``AuthoringSession``, and
       ``ViewportManager::expire(idleSeconds)``
     - ``isaacsim.viewports.authoring``, ``isaacsim.viewports.manager``
     - ``double`` seconds
   * - Wall-clock timeouts named ``*_timeout_ns`` or ``timeout_ns``, such as
       ``make_simulation(startup_timeout_ns=...)``,
       ``Simulation.wait_until_paused(timeout_ns=...)``, and the ``RemoteContext`` deadlines and poll
       intervals
     - ``isaacsim.simulation``, ``isaacsim.context.remote``
     - Integer nanoseconds
   * - ``CumotionWorldInterface`` poses, ``CumotionDebugVisualizer.update_poses``,
       ``GraphBasedMotionPlanner.plan_to_pose_target``, ``HolonomicController`` wheel and
       command-site orientations, and the Pink SE3 conversion helpers
     - ``isaacsim.robot_motion``
     - ``(w, x, y, z)``
   * - ``PhysicsScene.set_time_steps_per_second`` and ``get_time_steps_per_second``
     - ``isaacsim.client.prims``
     - Integer hertz
   * - ``NewtonConfig.default_steps_per_second``
     - ``isaacsim.physics_engines.newton``
     - Integer hertz
   * - ``VideoEncoder(max_fps=...)``
     - ``isaacsim.viewports.video``
     - Floating-point hertz
   * - ``StreamRegistry.subscribe(max_rate_hz=...)``
     - ``isaacsim.application.host``
     - Floating-point hertz

Some renderers and the application host still read the stage's up axis and units. On a simulation
stage, these values are always the convention.
