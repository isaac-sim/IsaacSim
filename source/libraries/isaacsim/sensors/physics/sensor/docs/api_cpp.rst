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

.. _isaacsim-sensors-physics-sensor-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/sensors/physics/sensor/DefaultModels.hpp``. Link ``isaacsim::sensors-physics-sensor``.
The public headers document each type. This page shows how to use them.

The sensor models are classes that implement ``SensorModel``: ``Imu`` and ``NoisyImu``
(``isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp``, which also names the outputs, each one
tensor of its name, and the filter-width attributes), ``JointState``
(``isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp``) and ``Contact``
(``isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp``). Each claims its schema by
default, and its constructor throws ``std::invalid_argument`` for a configuration it cannot serve.
An IMU model without a gravity reads the gravity of the scene's one ``PhysicsScene`` when it creates a
sensor. ``defaultModels()`` returns ``Imu()``, ``JointState()`` and ``Contact()``, the models that a provider
serves by default. To add your own sensors, start from this list, append your models, and pass the
list to ``makePhysicsProvider`` (below). To serve only your own sensors, build the list yourself.

.. code-block:: cpp

    #include <isaacsim/sensors/physics/sensor/DefaultModels.hpp>
    #include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>

    namespace sensor = isaacsim::sensors::physics::sensor;
    namespace models = isaacsim::sensors::models;

    isaacsim::sensors::interfaces::SensorModels sensorModels = sensor::defaultModels();

    // To use the noisy IMU in place of the ideal one:
    models::ImuNoise noise;
    noise.linearAccelerationStddev = 0.2;
    noise.angularVelocityStddev = 0.02;
    noise.seed = 1;
    sensorModels = { std::make_shared<sensor::NoisyImu>(noise) };

The shared ``Sensor`` and ``SensorModel`` contracts are documented in
:ref:`isaacsim-sensors-interfaces`. The provider that serves the models is described in
:ref:`isaacsim-sensors-physics-providers`.

Hand the sensors to a sensor participant
========================================

Include ``isaacsim/sensors/physics/sensor/PhysicsSensors.hpp``. ``makePhysicsProvider`` creates a
physics provider that serves the sensor models it is given, by default ``defaultModels()``, and
refuses a configuration it cannot serve. It returns the provider in a ``SensorProviderHandle`` (see
:ref:`isaacsim-sensors-interfaces`), which ``SensorParticipant::create``
(:ref:`isaacsim-sensors-participant`) takes by move under a token. A product routed to it by its
``isaac:sensor:provider`` token is served by the model whose schema its prim applies, so two
providers of one schema, such as an ideal and a noisy IMU, can share a participant when each
product of that schema names one:

.. code-block:: cpp

    #include <isaacsim/sensors/participant/SensorParticipant.hpp>
    #include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>

    namespace sensor = isaacsim::sensors::physics::sensor;
    namespace participant = isaacsim::sensors::participant;

    isaacsim::sensors::models::ImuNoise imuNoise;
    imuNoise.linearAccelerationStddev = 0.2;
    auto ideal = sensor::makePhysicsProvider();
    auto noisy = sensor::makePhysicsProvider(nullptr, {}, { std::make_shared<sensor::NoisyImu>(imuNoise) });
    // Check both results. /Render/Imu and /Render/NoisyImu author the tokens "ideal" and "noisy".
    participant::SensorParticipant::Providers providers;
    providers.emplace("ideal", std::move(ideal.getValue()));
    providers.emplace("noisy", std::move(noisy.getValue()));
    // The participant serves the enabled RenderProducts of its host that name "ideal" or "noisy".
    auto sensors = participant::SensorParticipant::create(
        context, isaacsim::common::interfaces::RationalRate{ 60, 1 }, "imus", std::move(providers));
