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

.. _isaacsim-sensors-participant-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/sensors/participant/SensorParticipant.hpp``, and link
``isaacsim::sensors-participant``. To read the frames it publishes, use
:ref:`isaacsim-sensors-outputs`. The public header documents each type. This page shows how to
use them together.

``SensorParticipant`` is configured, not subclassed. ``SensorParticipant::create`` takes the
context, the rate (``std::nullopt`` for a participant that is only attached reactively), a name, the
ready providers that sensor libraries create (``SensorProvider`` of
:ref:`isaacsim-sensors-interfaces`), keyed by token, and options.
:ref:`isaacsim-sensors-participant-api-python` describes the products it serves. It owns the
providers from the call on, also when it refuses them, and they serve its first initialization only:
to run again, create a new participant with new providers. The example creates the physics provider
of :ref:`isaacsim-sensors-physics-sensor`:

.. code-block:: cpp

    #include <isaacsim/sensors/participant/SensorParticipant.hpp>
    #include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>

    namespace participant = isaacsim::sensors::participant;
    namespace sensor = isaacsim::sensors::physics::sensor;

    // The provider reads through the participant's context and takes its token as its name.
    auto provider = sensor::makePhysicsProvider();
    // Check the result, then hand the handle over by move:
    participant::SensorParticipant::Providers providers;
    // The physics sensors of isaacsim.client.prims name this token by default.
    providers.emplace(sensor::g_kProviderToken, std::move(provider.getValue()));
    auto sensors = participant::SensorParticipant::create(
        context, isaacsim::common::interfaces::RationalRate{ 60, 1 }, "ovsensors", std::move(providers));

A provider context must not borrow state that the participant can outlive, because the
participant's destructor also destroys the providers.

.. code-block:: cpp

    simulation->attachParticipant("physics", physics, 1).getValue();
    simulation->attachParticipant("ovsensors", sensors.getValue(), 2, true, { "physics" }).getValue();

Attach the participant reactively, after the physics participant and triggered by it. In a Python
host, use ``make_participant`` from :ref:`isaacsim-sensors-participant-api-python`.
