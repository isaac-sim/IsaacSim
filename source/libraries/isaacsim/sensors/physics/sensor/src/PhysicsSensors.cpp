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

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/interfaces/Strings.hpp>
#include <isaacsim/sensors/physics/providers/PhysicsProvider.hpp>
#include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>
#include <ovsensors/ovsensors_provider.h>
#include <ovsensors/ovsensors_types.h>

#include <memory>
#include <string>
#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{
namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace providers = isaacsim::sensors::physics::providers;
using isaacsim::sensors::interfaces::SensorModels;
using isaacsim::sensors::interfaces::SensorProvider;
using isaacsim::sensors::interfaces::SensorProviderHandle;

} // namespace

interfaces::Result<SensorProviderHandle> makePhysicsProvider(std::shared_ptr<interfaces::IContext> context,
                                                             const std::string& name,
                                                             SensorModels models)
{
    ovsensors_provider_t bundle{};
    std::string diagnostic;
    // The sensors read the rigid-body views of the context and not the stage, because physics publishes only body
    // transforms to the stage.
    const ovsensors_api_status_t status = providers::details::createProviderWithDiagnostic(
        std::move(context), { name, std::move(models) }, &bundle, diagnostic);
    if (status == OVSENSORS_API_INVALID_ARGUMENT)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "physics provider: " + diagnostic });
    }
    if (status != OVSENSORS_API_SUCCESS)
    {
        std::string message =
            "could not create the physics provider (" + isaacsim::sensors::interfaces::statusName(status) + ")";
        if (!diagnostic.empty())
        {
            message += ": " + diagnostic;
        }
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, std::move(message) });
    }
    SensorProvider provider{ bundle, [](ovsensors_provider_t made) { (void)providers::details::destroyProvider(&made); } };
    // The sensors read the engine and write only through the participant's WorldState.
    provider.writesStage = false;
    provider.bind = [](ovsensors_provider_t made, const std::shared_ptr<interfaces::IContext>& participantContext,
                       const std::string& token) -> interfaces::Result<void>
    {
        providers::details::bindProvider(made, participantContext, token);
        return {};
    };
    return SensorProviderHandle(provider);
}

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
