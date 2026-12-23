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
 * @brief Python bindings of the sensor model base class and of the ovsensors provider that a sensor library hands to
 * a sensor participant.
 */

#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

namespace nb = nanobind;

NB_MODULE(_bindings, module)
{
    using isaacsim::sensors::interfaces::SensorModel;
    using isaacsim::sensors::interfaces::SensorProviderHandle;
    module.doc() =
        R"doc(Shared sensor contracts: sensor models, and the ovsensors provider that a sensor library hands to a
participant.)doc";
    // No constructor: a sensor library binds its concrete models as subclasses.
    nb::class_<SensorModel>(
        module, "SensorModel",
        R"doc(The sensor model for one applied schema: it creates the sensors of the prims that carry the schema and
measures them.

A sensor library binds its models as subclasses, for example ``Imu``, ``NoisyImu`` and ``JointState`` of
``isaacsim.sensors.physics.sensor``, and a provider serves the sensors of the models it is given. Python cannot
construct the base class. A model does not change after it is created, so one model can serve several providers.
)doc")
        .def_prop_ro(
            "schema", [](const SensorModel& model) { return model.schema(); },
            R"doc(The applied schema whose sensors the model creates.)doc");
    // No constructor: a sensor library creates the provider and returns it.
    nb::class_<SensorProviderHandle>(module, "SensorProvider",
                                     R"doc(An ovsensors provider that a sensor library created, ready to run sensors.

A sensor library creates the provider, for example with ``make_physics_provider`` of
``isaacsim.sensors.physics.sensor``. Python cannot construct one. Hand the provider to one sensor participant, for
example in the ``providers`` of ``isaacsim.sensors.participant.make_participant``: the participant then owns it, and
the provider is no longer ``available``. A provider that no participant takes is destroyed with this object.
)doc")
        .def_prop_ro("available", &SensorProviderHandle::holds,
                     R"doc(Whether the provider can still be handed to a participant.

``True`` until a participant takes the provider. A call that takes it takes it even if the participant is then
refused, so the provider is never available again.
)doc");
}
