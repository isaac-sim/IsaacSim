.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-sensors-participant-library:

.. _isaacsim-sensors-participant:

============================
isaacsim.sensors.participant
============================

Use ``isaacsim-sensors-participant`` to run sensors in an Isaac Sim simulation. The package
includes a native participant and a Python factory. It works independently of specific sensor
libraries. Each sensor library creates an OVSensors provider and passes it to the participant as a
``SensorProvider`` from :ref:`isaacsim-sensors-interfaces`.

A single ``SensorParticipant`` can run multiple providers in one OVSensors instance. On each
activation, it steps the sensors and publishes each sample as attributes on the RenderVars
selected by the sensor's RenderProduct. The host or a later participant can then read those
attributes from the simulation.

The participant is an ordinal participant (``IOrdinalParticipant``), because OVSensors attaches to
the simulation's OVStage instance and steps at a sealed ordinal, which a view participant does not
receive.

.. _isaacsim-sensors-participant-api-python:

Run providers
=============

``make_participant(context, rate, name, providers, *, host, max_merged_row_bytes, deadline, ...)``
creates the participant:

* ``context`` is the simulation data context that holds the products.
* ``rate`` is the activation rate of a fixed-rate attachment, or ``None`` for a participant that is
  only attached reactively, which ignores the rate. A participant without a rate that is attached at
  a fixed rate fails the run.
* ``name`` is the name that the participant adds to its messages.
* ``providers`` maps a token to each ready provider, which a sensor library creates.
* ``host`` is the host whose products the participant serves, 0 by default (see below).
* ``max_merged_row_bytes`` is the largest row, in bytes, that an activation merges with the rows of
  other RenderVars into one write: 64 KiB by default, and 0 merges nothing.
* ``deadline``, ``first_step_deadline`` and the other limits are described in
  :ref:`isaacsim-sensors-participant-failures`.

A provider can serve one participant for one initialization. Before taking ownership,
``make_participant`` checks the duration arguments and verifies that each provider is present,
available (``available`` is true) and listed only once. If a check fails, you keep all providers.
For example, if you supplied the same provider under two tokens, correct the mapping and retry.

Once the call takes ownership, you cannot reuse the providers, even if participant creation
fails later. For example, an empty participant name causes a failure after the transfer.
To run again, create a new participant with new providers.

Select a provider for each product
----------------------------------

At initialization, the participant finds the RenderProducts on the stage. It serves a product
when all three ``IsaacSensorPublicationAPI`` conditions hold.

* ``isaac:sensor:enabled`` is true (the default).
* ``isaac:sensor:host`` matches the participant's ``host`` (0 by default).
* ``isaac:sensor:provider`` names a key in ``providers``. The participant always selects a
  provider by token, even if there is only one provider. The provider receives no schema
  and decides whether it can serve the product.

The sensor ``define()`` methods in ``isaacsim.client.prims`` set these attributes through
``enabled=``, ``host=`` and ``provider=``. To use the defaults, register each provider with
its package's token.

* Rendered sensors use ``"full.rtx"``, the ``RENDERER_ID`` of ``isaacsim.rendering.full.rtx``.
* Physics sensors use ``"physics"``, the ``PROVIDER_TOKEN`` of ``isaacsim.sensors.physics.sensor``.

Give providers for the same sensor type distinct tokens. For example, use separate tokens for
an ideal IMU and a noisy IMU. ``make_physics_provider`` creates a provider for IMUs, joint state
sensors and contact sensors. See :ref:`isaacsim-sensors-physics-sensor` for a complete program
that runs IMUs and reads their samples.

Run one participant per host. Include every provider that the host's products name. For
example, if a camera shares a host with IMUs, include the camera provider too. All providers
on the participant share its steps, resets and limits. One slow or failing provider can stall
or reset the others (see :ref:`isaacsim-sensors-participant-failures`).

Changes to products and sensors
-------------------------------

When the participant starts serving a product, it creates a sensor and reads the product's
RenderVars. Removing or disabling the product, changing its host or changing its provider
token destroys the old sensor. The RenderVars retain their last frame, so
``sensor:frame:valid`` can stay true after the participant stops serving the product.

The participant lists the products again after a write that can create, remove or retype a
prim, or when it retries sensor creation. Listing costs about one microsecond per RenderProduct.
It reads all routing attributes again if the product list, routing attributes, prim types or
watched sensor settings change, or if it must retry.

OVSensors requires a sensor's configuration to stay fixed. When the participant creates a
sensor, it records its prims' applied schemas and attribute names, including schema defaults.
It excludes transforms and the renderer settings (``omni:rtx:*``) that OVRTX applies to every
RenderProduct and camera.

A write to a watched setting causes the participant to recreate the sensor at the next
activation. This resets the sensor's history. If OVStage no longer retains the changes since
the previous check, the participant reads all routing attributes again. It cannot detect
configuration edits from the missing history.

If a product has no samples
---------------------------

For an enabled product on its host, the participant logs a warning once per reason.

* The provider token is missing or unknown. The warning lists the available providers.
* The provider refuses the product.
* Another served product selects the same RenderVar, or this product selects it twice.
* The participant cannot read the RenderVars.

Other sensors keep running. The participant retries a refused product when you write a
routing attribute, even with its current value, or when the participant destroys a sensor.
It retries temporary provider failures and RenderVars that cannot yet resume at each
activation. If it cannot read a product's routing attributes, it logs the problem once
and leaves the product's current status unchanged. It skips disabled products and products
on other hosts without a warning.

Execution order
===============

Physics sensors such as the IMU read the latest engine state. The activation's input ordinal
identifies a stage snapshot, but it does not select an engine state. See
:ref:`isaacsim-sensors-physics-providers-observer`.

To sample each physics publication, attach the sensor participant reactively in the same
runtime. Put it immediately after the physics participant and select physics as its trigger
producer, as shown in :ref:`isaacsim-sensors-physics-sensor`. The simulation then runs the
sensor participant immediately after each publication at the same simulation time.

Each IMU's ``omni:sensor:frameRate`` selects the activations at which it samples. The
scheduled IMU example uses two participants.

* The reactive participant runs at 60 Hz because physics publishes every step. The 60 Hz IMU
  samples at each physics publication after time zero. The 15.5 Hz IMU samples at the
  first publication that reaches each sample time, three or four physics steps apart.
* The 200 Hz IMU needs more samples than physics publishes. A separate participant runs at a
  fixed rate of 200 Hz, after physics when their times coincide. Its samples between physics
  steps repeat the latest physics state. The IMU's RenderProduct selects this participant's
  host with ``isaac:sensor:host``.

Physics can be suspended while a reactive sensor participant follows it. When physics resumes after
simulation time passed its next step, the participant resets its sensors (see ``executeNative``
below). Its sample times follow simulation time, which runs ahead of the times that physics reports
by about the suspended span.

Participant lifecycle
=====================

A fixed-rate attachment activates the participant at the rate of its orchestration ``Cadence``. A
reactive attachment activates it when physics publishes, and the host does not query its
``Cadence``. These are its lifecycle steps:

``initializeNative``
   Keeps the stage open until ``close``, so its owner cannot close it under the participant.
   Creates the OVSensors instance from the providers, in token order, and attaches it to the stage.
   It then discovers the products it serves, creates a sensor for each, and resolves the RenderVars
   that the product selects. A stage with no product to serve is valid. A failure to create the
   instance or to read the products cleans up and fails the initialization.

``executeNative``
   An activation with no elapsed time steps nothing. When its time is not zero, it sets the sensor
   clock origin to that time. Each other activation first follows the products of the stage, unless
   a step or a reset of the providers is still pending, then steps every sensor at the input
   ordinal, fetches the result set, publishes the newest frame of each sensor, and releases the
   results. An activation that does not publish its output steps the sensors and writes nothing.

   The activation epoch changes after simulation time passed a suspended participant's next
   activation: for a fixed-rate attachment, at the first activation after the participant resumes;
   for a reactive attachment, at the first activation triggered, directly or through other reactive
   participants, by the output of a producer that resumed. The participant then resets the sensors,
   so that no sensor differentiates across the gap.

``close``
   Releases the publishers, destroys the sensors, then the OVSensors instance, which detaches it
   from the stage, then the providers. If a step is still running, ``close`` fails and you can call
   it again.

Published frames
================

For each RenderVar in the ``orderedVars`` list of the sensor's RenderProduct, the participant writes
the current frame of the output that the RenderVar's ``sourceName`` names to the output attributes
that :ref:`isaacsim-sensors-outputs` defines and reads: the output's tensor of that name, such as
a camera's ``LdrColor`` or an IMU's ``SpecificForce``, or, when the output holds no such tensor,
all of it, such as a lidar's ``PointCloud``. A product must name exactly one sensor prim and select
at least one RenderVar. An output that no RenderVar names is not published. You do not author the
attributes first, because a running simulation creates them.

Each RenderVar carries the output of one product. Do not let two participants publish to the same
RenderVar: they would write one frame over the other, and the participant cannot detect it.

The participant stores the writes of all its sensors through its own world state, at the output
ordinal of the activation, as one unit. It merges the rows of one attribute across RenderVars into
one write, up to ``max_merged_row_bytes`` per row (``SensorParticipantOptions::maxMergedRowBytes``,
set when the participant is created); a larger row, such as an image, keeps its own write. It checks
all writes before it stores any, so a write that fails its check leaves nothing stored. A write that
fails after storing began fails the activation, which leaves its ordinal unsealed. The participant
never removes an attribute, so it can also run in another process that joins the simulation.

When no sample is due at a step, the sensor holds: the participant writes nothing for it, and the
last frame stays, unless a reset of the providers made it stale, which invalidates it. For a sensor
that fails or has no sample to publish, see :ref:`isaacsim-sensors-participant-failures`.

.. toctree::
   :maxdepth: 1

   failures
   api_cpp
   development
