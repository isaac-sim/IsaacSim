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

.. _isaacsim-sensors-physics-providers-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

The physics provider has one public entry point, ``makePhysicsProvider`` of
:ref:`isaacsim-sensors-physics-sensor`: include
``isaacsim/sensors/physics/sensor/PhysicsSensors.hpp`` and link
``isaacsim::sensors-physics-sensor``. It returns the provider in a ``SensorProviderHandle``, which
destroys it unless a sensor participant takes it:

.. code-block:: cpp

    #include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>

    namespace sensor = isaacsim::sensors::physics::sensor;

    // defaultModels() are the ideal IMU, the joint state and the contact sensor models.
    auto provider = sensor::makePhysicsProvider(context, "my.provider", sensor::defaultModels());
    if (!provider)
    {
        // Handle provider.getError(): INVALID_ARGUMENT names the setting that is not valid.
    }
    // Hand std::move(provider.getValue()) to a sensor participant under a token.

The models must not be empty, and their applied schemas must be distinct. A provider claims each
schema once. To add a sensor type, see :ref:`isaacsim-sensors-physics-sensor`.

``isaacsim/sensors/physics/providers/PhysicsProvider.hpp`` declares, in the ``details`` namespace,
the factory that ``makePhysicsProvider`` calls, the ``ProviderConfig`` it takes and the function
that destroys its provider. They are internal: link ``isaacsim::sensors-physics-providers`` only to
test the provider through its OVSensors vtable.
