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

#include "details/SceneAttributes.hpp"

#include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysxScene.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics_scenes
{

namespace
{

/** @brief Pairs a GPU configuration field with the PhysX attribute backing it. */
struct GpuConfigurationField
{
    std::optional<array::Array> PhysxGpuConfiguration::*member;
    const char* attributeName;
};

/** @brief Mapping between the GPU configuration fields and their PhysX attributes. */
constexpr std::array<GpuConfigurationField, 12> g_kGpuConfigurationFields = {
    { { &PhysxGpuConfiguration::gpuCollisionStackSize, "physxScene:gpuCollisionStackSize" },
      { &PhysxGpuConfiguration::gpuFoundLostAggregatePairsCapacity, "physxScene:gpuFoundLostAggregatePairsCapacity" },
      { &PhysxGpuConfiguration::gpuFoundLostPairsCapacity, "physxScene:gpuFoundLostPairsCapacity" },
      { &PhysxGpuConfiguration::gpuHeapCapacity, "physxScene:gpuHeapCapacity" },
      { &PhysxGpuConfiguration::gpuMaximumDeformableSurfaceContacts, "physxScene:gpuMaxDeformableSurfaceContacts" },
      { &PhysxGpuConfiguration::gpuMaximumDeformableVolumeContacts, "physxScene:gpuMaxDeformableVolumeContacts" },
      { &PhysxGpuConfiguration::gpuMaximumPartitionCount, "physxScene:gpuMaxNumPartitions" },
      { &PhysxGpuConfiguration::gpuMaximumParticleContacts, "physxScene:gpuMaxParticleContacts" },
      { &PhysxGpuConfiguration::gpuMaximumRigidContactCount, "physxScene:gpuMaxRigidContactCount" },
      { &PhysxGpuConfiguration::gpuMaximumRigidPatchCount, "physxScene:gpuMaxRigidPatchCount" },
      { &PhysxGpuConfiguration::gpuTemporaryBufferCapacity, "physxScene:gpuTempBufferCapacity" },
      { &PhysxGpuConfiguration::gpuTotalAggregatePairsCapacity, "physxScene:gpuTotalAggregatePairsCapacity" } }
};

} // namespace

PhysxScene::PhysxScene(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : PhysicsScene(std::move(context), paths)
{
}

PhysxScene PhysxScene::define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    PhysxScene scenes(context, PhysicsScene::define(context, paths).paths());
    scenes.applyApi("PhysxSceneAPI");
    return scenes;
}

void PhysxScene::setDeltaTimes(const array::Array& deltaTimes, const std::optional<array::Array>& indices) const
{
    details::validateDeltaTimes(deltaTimes);
    this->setTimeStepsPerSecond(details::deltaTimesToTimeStepsPerSecond(deltaTimes), indices);
}

array::Array PhysxScene::getDeltaTimes(const std::optional<array::Array>& indices) const
{
    return details::timeStepsPerSecondToDeltaTimes(this->getTimeStepsPerSecond(indices));
}

void PhysxScene::setTimeStepsPerSecond(const array::Array& timeStepsPerSecond,
                                       const std::optional<array::Array>& indices) const
{
    // Validates the frequencies and keeps the solver-agnostic step frequency in sync.
    PhysicsScene::setTimeStepsPerSecond(timeStepsPerSecond, indices);
    this->setAttributeValues("physxScene:timeStepsPerSecond", timeStepsPerSecond, indices);
}

array::Array PhysxScene::getTimeStepsPerSecond(const std::optional<array::Array>& indices) const
{
    // 'define' applies the PhysX schema to every defined prim; wrapped prims that lack it fall back to the
    // solver-agnostic attribute, which requires the Newton scene schema instead.
    if (!details::allHaveApi(*this, "PhysxSceneAPI", indices))
    {
        return PhysicsScene::getTimeStepsPerSecond(indices);
    }
    // The PhysX attribute is unsigned; report the dtype of the solver-agnostic attribute, as the sibling scenes do.
    return details::readArray(*this, "physxScene:timeStepsPerSecond", indices).toDtype(array::Dtype::Int32());
}

void PhysxScene::setSolverTypes(const std::variant<std::string, std::vector<std::string>>& solverTypes,
                                const std::optional<array::Array>& indices) const
{
    details::writeTokens(*this, "physxScene:solverType", solverTypes, { "TGS", "PGS" }, "solver_types", indices);
}

std::vector<std::string> PhysxScene::getSolverTypes(const std::optional<array::Array>& indices) const
{
    return details::readTokens(*this, "physxScene:solverType", indices);
}

void PhysxScene::setBroadphaseTypes(const std::variant<std::string, std::vector<std::string>>& broadphaseTypes,
                                    const std::optional<array::Array>& indices) const
{
    details::writeTokens(
        *this, "physxScene:broadphaseType", broadphaseTypes, { "MBP", "GPU", "SAP" }, "broadphase_types", indices);
}

std::vector<std::string> PhysxScene::getBroadphaseTypes(const std::optional<array::Array>& indices) const
{
    return details::readTokens(*this, "physxScene:broadphaseType", indices);
}

void PhysxScene::setEnabledGpuDynamics(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("physxScene:enableGPUDynamics", enabled, indices);
    // GPU dynamics does not support CCD, so the two settings are mutually exclusive: turning this one
    // on turns CCD off on those same prims. The attribute is written directly rather than through
    // setEnabledCcds, which would apply the reciprocal rule and undo this one.
    if (array::any(enabled).item<bool>())
    {
        this->setAttributeValues("physxScene:enableCCD", !enabled && this->getEnabledCcds(indices), indices);
    }
}

array::Array PhysxScene::getEnabledGpuDynamics(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "physxScene:enableGPUDynamics", indices);
}

void PhysxScene::setEnabledCcds(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("physxScene:enableCCD", enabled, indices);
    // The reciprocal of the rule in setEnabledGpuDynamics: turning CCD on turns GPU dynamics off on
    // those same prims, so the wrapper cannot leave both enabled at once.
    if (array::any(enabled).item<bool>())
    {
        this->setAttributeValues(
            "physxScene:enableGPUDynamics", !enabled && this->getEnabledGpuDynamics(indices), indices);
    }
}

array::Array PhysxScene::getEnabledCcds(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "physxScene:enableCCD", indices);
}

void PhysxScene::setEnabledStabilizations(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("physxScene:enableStabilization", enabled, indices);
}

array::Array PhysxScene::getEnabledStabilizations(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "physxScene:enableStabilization", indices);
}

void PhysxScene::setGpuConfiguration(const PhysxGpuConfiguration& configuration,
                                     const std::optional<array::Array>& indices) const
{
    for (const auto& field : g_kGpuConfigurationFields)
    {
        const std::optional<array::Array>& values = configuration.*(field.member);
        if (values.has_value())
        {
            this->setAttributeValues(field.attributeName, *values, indices);
        }
    }
}

PhysxGpuConfiguration PhysxScene::getGpuConfiguration(const std::optional<array::Array>& indices) const
{
    PhysxGpuConfiguration configuration;
    for (const auto& field : g_kGpuConfigurationFields)
    {
        configuration.*(field.member) = details::readArray(*this, field.attributeName, indices);
    }
    return configuration;
}

} // namespace physics_scenes
} // namespace prims
} // namespace client
} // namespace isaacsim
