.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-sensors-interfaces:

===========================
isaacsim.sensors.interfaces
===========================

The ``isaacsim-sensors-interfaces`` package supplies shared C++ contracts for sensor implementations
and providers: ``Sensor``, ``SensorModel``, ``SensorSpec``, ``Sample``, and ``SampleTensor``.
It also supplies OVSensors string conversion helpers and status names. It has no concrete
sensor models, physics-engine integration, or simulation participant.

Include ``isaacsim/sensors/interfaces/Sensor.hpp`` and link ``isaacsim::sensors-interfaces``.
The public C++ namespace is ``isaacsim::sensors::interfaces``. The C++ SDK is header-only.

Each ``SensorModel`` handles one applied schema. It creates sensors for prims with that schema and
takes measurements. For example, the IMU and joint state sensor in
:ref:`isaacsim-sensors-physics-sensor` implement this interface. Physics sensors use the
measurement models in :ref:`isaacsim-sensors-models`, such as ``ImuModel`` and ``NoisyImuModel``.

The sensor library creates an OVSensors provider. It passes the provider to the :ref:`sensor
participant <isaacsim-sensors-participant>` through the shared ``SensorProvider`` interface. This
lets the two libraries work independently.

Hand a provider to a participant
================================

In C++, a sensor library returns a ``SensorProviderHandle`` that contains the OVSensors provider
bundle and its cleanup function. Move the handle to a participant to transfer ownership. If you
discard the handle without transferring ownership, the handle destroys the provider.

In Python, ``isaacsim.sensors.interfaces`` exposes the handle as ``SensorProvider``. Call a
factory such as ``make_physics_provider`` from :ref:`isaacsim-sensors-physics-sensor`. You cannot
construct the handle directly. Only one participant can take the provider. Once it does,
``available`` becomes ``False``.

The package also binds ``SensorModel`` and its ``schema``, so a sensor library can bind its sensor
models as subclasses and take a list of them for a provider, such as the ``models`` of
``make_physics_provider``. Python cannot construct the base class.

Sensor lifecycle
================

A sensor type implements ``SensorModel`` and ``Sensor``. The physics provider uses these
contracts as follows.

``SensorModel``
   ``schema()`` is the applied schema that the sensors carry. ``create(context, spec)`` takes the
   ``SensorSpec`` (the adopted RenderProduct and the sensor prims behind it). It resolves the
   rigid bodies that the sensor needs, reads the settings that the prim authors through the context,
   and returns the sensor. For a descriptor that it cannot serve, it throws ``StatusError`` with
   ``StatusCode::eInvalidArgument``. The provider reports this as ``INVALID_ARGUMENT``. If a body
   cannot be resolved, it throws another exception, which the provider reports as ``OP_FAILED``.

``Sensor``
   ``compute(elapsed)`` reads the bodies of the sensor and returns a ``Sample``. ``elapsed`` is the
   length of the step, a ``common::interfaces::Duration`` of integer nanoseconds of simulation time.
   It is not negative but can be zero, for a step shorter than half a nanosecond, so a sensor must
   handle a zero length, for example by not dividing by it. The provider calls it on the sensor
   itself, so what the sensor keeps between steps advances with each call. It returns no value when
   there is no sample yet, which the provider reports as an invalid output. It throws when a body
   cannot be read: this sensor fails this step and its history resets, and the other sensors are not
   affected. ``reset()`` forgets the history, and ``invalidSample()`` gives the layout of an invalid
   output. A step that fails as a whole after its sensors computed, which happens only when memory
   runs out, answers ``RESET_REQUIRED``, and the provider refuses to step until a reset has called
   ``reset()`` on every sensor.

Each tensor of a sample is one output, named after the tensor, such as ``SpecificForce``: a
RenderVar whose ``sourceName`` names it publishes it. Each tensor has a distinct, nonempty name and
a float64 ``common::array::Array`` on the CPU. The array carries its shape. A sample that does not
follow these rules fails the sensor for that step. The provider serves CPU tensors only.

Every step or only due steps
----------------------------

The provider calls ``compute`` on every step in which the sensor takes part, whether a sample is due
or not, unless ``needsEveryStep()`` returns false. A sensor that reads its whole sample from the
latest engine state, as the IMU does, returns false. The provider then computes it only when a
sample is due. What it keeps, such as a noise generator or a window of samples, advances by sample
and not by physics step. The default is true, for a sensor that has history.

.. toctree::
   :maxdepth: 1

   api_cpp
