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

.. _isaacsim-sensors-models-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Find the CMake package ``isaacsim_sensors_models`` and link ``isaacsim::sensors-models``.
Include the headers for the model and filter types that you use.
The public headers document each type. This page shows how to use them.

A model measures a ``RigidBodyState``. The module reads no engine, so you can use a model without a
simulation. The headers are ``isaacsim/sensors/models/RigidBodyState.hpp``,
``isaacsim/sensors/models/RigidBodyStates.hpp``, ``isaacsim/sensors/models/Noise.hpp``,
``isaacsim/sensors/models/imu/ImuModel.hpp``, ``isaacsim/sensors/models/imu/NoisyImuModel.hpp``, and
``isaacsim/sensors/models/imu/ImuFilter.hpp``. The joint state sensor reads a ``JointStateSample``
and checks it with its ``isUsable()``, which
``isaacsim/sensors/models/joint_state/JointStateSample.hpp`` declares. The contact sensor reads
``ContactRecords`` and applies a ``ContactModel`` to them, both of which
``isaacsim/sensors/models/contact/ContactModel.hpp`` declares.

.. code-block:: cpp

    #include <isaacsim/sensors/models/imu/ImuFilter.hpp>
    #include <isaacsim/sensors/models/imu/ImuModel.hpp>
    #include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>

    namespace models = isaacsim::sensors::models;

    models::RigidBodyState state;
    state.linearAcceleration = models::vec3(0.0, 0.0, 0.0); // A body at rest; specificForce is +9.81 along z.

    models::ImuModel imu(models::vec3(0.0, 0.0, -9.81));
    models::ImuSample sample = imu.measure(state);

    // The noisy IMU adds Gaussian noise to the ideal values.
    models::ImuNoise noise;
    noise.linearAccelerationStddev = 0.2;
    noise.angularVelocityStddev = 0.02;
    noise.seed = 1;
    models::NoisyImuModel noisyImu(models::vec3(0.0, 0.0, -9.81), noise);
    models::ImuSample noisySample = noisyImu.measure(state);

    // The filter averages the latest samples.
    models::ImuFilter filter(models::ImuFilterWidths{ 4, 1, 1 });
    models::ImuSample averaged = filter.apply(sample);

These classes measure; they are building blocks. To serve IMUs through a provider, use the ``Imu``
and ``NoisyImu`` sensor models of :ref:`isaacsim-sensors-physics-sensor`, which create the sensors of
the IMU prims and measure them with these classes.
