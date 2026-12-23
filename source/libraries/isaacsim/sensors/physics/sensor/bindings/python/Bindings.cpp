// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file
 * @brief Python bindings of the physics provider and the sensor models that it serves.
 */

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>
#include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>
#include <isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>
#include <isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <array>
#include <cstdint>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace nb = nanobind;

namespace
{

namespace interfaces = isaacsim::common::interfaces;
using isaacsim::common::array::Array;
using isaacsim::sensors::interfaces::SensorModel;

/** World gravity as a model vector, or no value to read the scene's. */
std::optional<Array> gravityOf(const std::optional<std::array<double, 3>>& gravity)
{
    if (!gravity)
    {
        return std::nullopt;
    }
    return isaacsim::sensors::models::vec3((*gravity)[0], (*gravity)[1], (*gravity)[2]);
}

/** World gravity of a model as Python reads it: an (x, y, z) tuple, or None when the sensors read the scene's. */
std::optional<std::tuple<double, double, double>> gravityTuple(const std::optional<Array>& gravity)
{
    if (!gravity)
    {
        return std::nullopt;
    }
    const auto values = gravity->flatten().get<std::vector<double>>();
    return std::make_tuple(values[0], values[1], values[2]);
}

} // namespace

NB_MODULE(_bindings, module)
{
    namespace sensor = isaacsim::sensors::physics::sensor;
    using isaacsim::common::interfaces::bindings::checked;
    // Register IContext and StatusError, which a raised failure carries, and SensorModel and SensorProvider, the base
    // of the models and the type that make_physics_provider returns.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.sensors.interfaces");
    module.doc() = R"doc(The physics provider and the sensor models that it serves to a sensor participant.)doc";
    module.attr("PROVIDER_TOKEN") = sensor::g_kProviderToken;
    nb::class_<sensor::Imu, SensorModel>(module, "Imu", nb::is_final(),
                                         R"doc(The ideal IMU sensor model, which serves ``IsaacImuSensor`` prims.

The model claims the ``IsaacImuSensorAPI`` schema. Each IMU product names one ``IsaacImuSensor`` prim that is mounted on
a rigid body, with no local transform that offsets, rotates or mirrors it. Its ``orderedVars`` select the outputs to
publish from ``SpecificForce``, ``AngularVelocity``, ``Orientation`` and ``CoordinateAcceleration``. The IMU averages
its outputs over the filter widths of its prim. The model does not change after it is created, so one model can serve
several providers.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.physics.sensor import Imu

    >>> imu = Imu(gravity=[0.0, 0.0, -9.81])
    >>> imu.schema
    'IsaacImuSensorAPI'
    >>> imu.gravity
    (0.0, 0.0, -9.81)
)doc")
        .def(
            "__init__",
            [](sensor::Imu* self, const std::optional<std::array<double, 3>>& gravity)
            { new (self) sensor::Imu(gravityOf(gravity)); },
            nb::kw_only(), nb::arg("gravity") = nb::none(),
            R"doc(Create the ideal IMU model.

Args:
    gravity: World gravity vector (x, y, z) in m/s^2. If ``None``, each IMU reads the gravity of the one
        ``PhysicsScene`` of its context when it is created.

Raises:
    ValueError: If ``gravity`` is not finite.
    TypeError: If ``gravity`` does not have three components.
)doc")
        .def_prop_ro(
            "gravity", [](const sensor::Imu& model) { return gravityTuple(model.gravity()); },
            R"doc(The world gravity vector (x, y, z) in m/s^2.

``None`` if each IMU reads the gravity of the scene.)doc");
    nb::class_<sensor::NoisyImu, SensorModel>(
        module, "NoisyImu", nb::is_final(), R"doc(The noisy IMU sensor model, which serves ``IsaacImuSensor`` prims.

The model claims the ``IsaacImuSensorAPI`` schema, with the same prims and outputs as ``Imu``. It adds zero-mean
Gaussian noise to the linear accelerations and to ``AngularVelocity``, then averages over the filter widths of its
prim, as the ideal IMU does. Each IMU draws its own noise, from the seed and the path of its prim. A provider claims a
schema once, so to run ideal and noisy IMUs in one participant, give each model its own provider and route each IMU
product to one with its ``isaac:sensor:provider`` token.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.physics.sensor import NoisyImu

    >>> imu = NoisyImu(linear_acceleration_stddev=0.2, angular_velocity_stddev=0.02, seed=1)
    >>> imu.schema
    'IsaacImuSensorAPI'
    >>> imu.linear_acceleration_stddev, imu.angular_velocity_stddev, imu.seed, imu.gravity
    (0.2, 0.02, 1, None)
)doc")
        .def(
            "__init__",
            [](sensor::NoisyImu* self, double linearAccelerationStddev, double angularVelocityStddev, uint64_t seed,
               const std::optional<std::array<double, 3>>& gravity)
            {
                isaacsim::sensors::models::ImuNoise noise;
                noise.linearAccelerationStddev = linearAccelerationStddev;
                noise.angularVelocityStddev = angularVelocityStddev;
                noise.seed = seed;
                new (self) sensor::NoisyImu(noise, gravityOf(gravity));
            },
            nb::kw_only(), nb::arg("linear_acceleration_stddev") = 0.0, nb::arg("angular_velocity_stddev") = 0.0,
            nb::arg("seed") = 0, nb::arg("gravity") = nb::none(),
            R"doc(Create the noisy IMU model.

Args:
    linear_acceleration_stddev: Standard deviation of the noise on the acceleration, in m/s^2. It must be finite and
        not negative.
    angular_velocity_stddev: Standard deviation of the noise on the angular velocity, in rad/s. It must be finite and
        not negative.
    seed: Seed of the noise generator. The same seed and IMU prim path give the same noise.
    gravity: World gravity vector (x, y, z) in m/s^2. If ``None``, each IMU reads the gravity of the one
        ``PhysicsScene`` of its context when it is created.

Raises:
    ValueError: If a standard deviation is negative or not finite, or ``gravity`` is not finite.
    TypeError: If ``gravity`` does not have three components, or ``seed`` is not an unsigned 64-bit integer.
)doc")
        .def_prop_ro(
            "linear_acceleration_stddev",
            [](const sensor::NoisyImu& model) { return model.noise().linearAccelerationStddev; },
            R"doc(The standard deviation of the noise on the acceleration, in m/s^2.)doc")
        .def_prop_ro(
            "angular_velocity_stddev", [](const sensor::NoisyImu& model) { return model.noise().angularVelocityStddev; },
            R"doc(The standard deviation of the noise on the angular velocity, in rad/s.)doc")
        .def_prop_ro(
            "seed", [](const sensor::NoisyImu& model) { return model.noise().seed; },
            R"doc(The seed of the noise generator, which each IMU mixes with the path of its prim.)doc")
        .def_prop_ro(
            "gravity", [](const sensor::NoisyImu& model) { return gravityTuple(model.gravity()); },
            R"doc(The world gravity vector (x, y, z) in m/s^2.

``None`` if each IMU reads the gravity of the scene.)doc");
    nb::class_<sensor::JointState, SensorModel>(
        module, "JointState", nb::is_final(),
        R"doc(The joint state sensor model, which serves ``IsaacJointStateSensor`` prims.

The model claims the ``IsaacJointStateSensorAPI`` schema. A joint state product names one ``IsaacJointStateSensor``
prim, which is a child of the articulation that it reads. The ``orderedVars`` of the product select the outputs to
publish from ``Positions``, ``Velocities`` and ``Efforts``, each with one value for each degree of freedom, in
articulation order: radians and radians per second for a revolute DOF, meters and meters per second for a prismatic
one. ``Efforts`` is the applied effort (projected joint force), in N·m for a revolute DOF and N for a prismatic one,
as every simulation stage is in meters and kilograms. It is invalid where the engine does not serve projected joint
forces, and a warning at creation says how to enable it.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.physics.sensor import JointState

    >>> JointState().schema
    'IsaacJointStateSensorAPI'
)doc")
        .def(nb::init<>(), R"doc(Create the joint state sensor model.)doc");
    nb::class_<sensor::Contact, SensorModel>(module, "Contact", nb::is_final(),
                                             R"doc(The contact sensor model, which serves ``IsaacContactSensor`` prims.

The model claims the ``IsaacContactSensorAPI`` schema. The parent of the sensor prim is the rigid body that it reads;
on PhysX it needs the ``PhysxContactReportAPI`` schema. The outputs are ``ForceMagnitude``, the length of the net contact
force clamped to the maximum of the prim's ``threshold``, and ``InContact``, whether it reaches the minimum. With a
``radius`` above 0, only the contacts within that distance of the prim count. If the product selects ``Contacts``, the
sensor also outputs the contacts, with the ``Position``, ``Normal`` and ``Impulse`` channels that it lists.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.physics.sensor import Contact

    >>> Contact().schema
    'IsaacContactSensorAPI'
)doc")
        .def(nb::init<>(), R"doc(Create the contact sensor model.)doc");
    module.def(
        "make_physics_provider",
        [](std::shared_ptr<interfaces::IContext> context, const std::optional<std::string>& name,
           const std::optional<std::vector<std::shared_ptr<SensorModel>>>& models)
        {
            if (!models)
            {
                return checked(sensor::makePhysicsProvider(std::move(context), name.value_or("")));
            }
            return checked(sensor::makePhysicsProvider(
                std::move(context), name.value_or(""),
                isaacsim::sensors::interfaces::SensorModels(models->begin(), models->end())));
        },
        nb::arg("context").none() = nb::none(), nb::arg("name").none() = nb::none(), nb::kw_only(),
        nb::arg("models").none() = nb::none(),
        R"doc(Create a physics provider that serves the given sensor models to one sensor participant.

Hand the provider to ``isaacsim.sensors.participant.make_participant`` in its ``providers``, keyed by
``PROVIDER_TOKEN`` (``"physics"``), which the ``define`` methods of the physics sensors of ``isaacsim.client.prims``
author on their products by default, with a RenderVar for each default output. Each quantity that a sensor measures is
an output of its own, named after the quantity, such as ``SpecificForce`` or ``Positions``, which a RenderVar whose
``sourceName`` names it publishes. A provider serves one participant, so create one for each participant.

A product whose token names this provider is served by the model whose schema its sensor prim applies. To run two
models of one schema in one participant, such as an ideal and a noisy IMU, create a provider for each and give each
product the token of its provider.

The sensors read the latest state through the provider's context, which it keeps a reference to and which must supply
the state required by each sensor model. To sample after physics, trigger the participant from the physics
participant or, for IMUs faster than physics, run it at a fixed rate after physics.

Args:
    context: Simulation data context that the sensors read through, or None, the default, to read through the
        context of the sensor participant that runs the provider.
    name: Name of the provider, which ovsensors uses in its logs, or None, the default, for its token.
    models: The sensor models, at most one for each schema, for example ``[NoisyImu(seed=1)]``. If ``None``,
        ``[Imu(), JointState(), Contact()]``: the ideal IMU, which reads the gravity of the scene, the joint state
        sensor and the contact sensor.

Returns:
    The provider, available until a participant takes it.

Raises:
    StatusError: If ``models`` is empty, holds None, or two models serve the same schema.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, NoisyImu, make_physics_provider

    >>> provider = make_physics_provider(models=[NoisyImu(linear_acceleration_stddev=0.2)])
    >>> provider.available
    True
    >>> providers = {PROVIDER_TOKEN: provider}
)doc");
}
