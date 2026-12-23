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

#include "../details/Arguments.hpp"
#include "details/EngineData.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{

namespace array = isaacsim::common::array;

namespace
{

constexpr float g_kRadiansToDegrees = 57.29577951308f;
constexpr float g_kDegreesToRadians = 0.01745329252f;

constexpr char g_kLinearVelocity[] = "physics:velocity";
constexpr char g_kAngularVelocity[] = "physics:angularVelocity";


// Build a zero-filled (count, 3) component, overwritten by the given data when it is defined.
array::Array buildVectorComponent(int64_t count, const std::optional<array::Array>& data)
{
    array::Array component = array::zeros({ count, 3 }, array::Dtype::Float32());
    if (data.has_value())
    {
        component.set(*data);
    }
    return component;
}

} // namespace

RigidBody::RigidBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : isaacsim::client::prims::Xform(std::move(context), paths, std::nullopt)
{
}

size_t RigidBody::numShapes() const
{
    return static_cast<size_t>(details::readIntegerMetadata(*this, "rigid-body:num-shapes").at(0));
}

std::tuple<array::Array, array::Array> RigidBody::getWorldPoses(const std::optional<array::Array>& indices,
                                                                const std::string& rotationFormat) const
{
    if (_resolveIndexedSize(indices) == 0)
    {
        // Match the float32 precision of the context's packed poses.
        auto [positions, orientations] = Xform::getWorldPoses(indices, rotationFormat);
        return { positions.toDtype(array::Dtype::Float32()), orientations.toDtype(array::Dtype::Float32()) };
    }
    auto [positions, orientations] = details::readSplitField(*this, "rigid-body:transforms", { 7 }, 3, indices);
    return { positions, details::fromXyzw(orientations, rotationFormat) };
}

void RigidBody::setWorldPoses(const std::optional<array::Array>& positions,
                              const std::optional<array::Array>& orientations,
                              const std::optional<array::Array>& indices,
                              const std::string& rotationFormat) const
{
    details::writeWorldPoseField(
        *this, "rigid-body:transforms", _resolveIndexedSize(indices), positions, orientations, indices, rotationFormat);
}

void RigidBody::applyForces(const array::Array& forces, const std::optional<array::Array>& indices) const
{
    setAttributeValues("forces", forces.reshape({ -1, 3 }), indices);
}

void RigidBody::applyForcesAndTorquesAtPositions(const std::optional<array::Array>& forces,
                                                 const std::optional<array::Array>& torques,
                                                 const std::optional<array::Array>& positions,
                                                 const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ forces.has_value(), torques.has_value() }, "'forces' and 'torques'");
    // The wrench buffer is write-only, so undefined components default to zero rather than to their current values
    const int64_t count = _resolveIndexedSize(indices);
    const array::Array wrenches =
        details::joinArrays({ buildVectorComponent(count, forces), buildVectorComponent(count, torques),
                              buildVectorComponent(count, positions) });
    setAttributeValues("rigid-body:apply-forces-and-torques-at-position", wrenches, indices);
}

array::Array RigidBody::getInertias(const std::optional<array::Array>& indices, bool inverse) const
{
    return std::get<array::Array>(
        this->getAttributeValues(inverse ? "rigid-body:inv-inertias" : "rigid-body:inertias", indices));
}

void RigidBody::setInertias(const array::Array& inertias, const std::optional<array::Array>& indices) const
{
    setAttributeValues("rigid-body:inertias", inertias.reshape({ -1, 9 }), indices);
}

std::tuple<array::Array, array::Array> RigidBody::getComs(const std::optional<array::Array>& indices) const
{
    return details::readSplitField(*this, "rigid-body:coms", { 7 }, 3, indices);
}

void RigidBody::setComs(const std::optional<array::Array>& positions,
                        const std::optional<array::Array>& orientations,
                        const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ positions.has_value(), orientations.has_value() }, "'positions' and 'orientations'");
    details::writeSplitField(*this, "rigid-body:coms", { 7 }, 3, positions, orientations, indices);
}

RigidBody RigidBody::apply(const std::shared_ptr<interfaces::IContext>& context,
                           const interfaces::Paths& paths,
                           const std::optional<array::Array>& masses,
                           const std::optional<array::Array>& densities)
{
    RigidBody rigidBodies(context, paths);
    rigidBodies.applyPhysicsApis();
    if (masses.has_value())
    {
        rigidBodies.setMasses(*masses);
    }
    if (densities.has_value())
    {
        rigidBodies.setDensities(*densities);
    }
    return rigidBodies;
}

void RigidBody::applyPhysicsApis(const std::optional<array::Array>& indices) const
{
    this->applyApi("PhysicsMassAPI", std::nullopt, indices);
    this->applyApi("PhysicsRigidBodyAPI", std::nullopt, indices);
    this->applyApi("PhysxRigidBodyAPI", std::nullopt, indices);
}

void RigidBody::removePhysicsApis(const std::optional<array::Array>& indices) const
{
    this->removeApi("PhysicsRigidBodyAPI", std::nullopt, indices);
    this->removeApi("PhysxRigidBodyAPI", std::nullopt, indices);
}

void RigidBody::setVelocities(const std::optional<array::Array>& linearVelocities,
                              const std::optional<array::Array>& angularVelocities,
                              const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ linearVelocities.has_value(), angularVelocities.has_value() },
                               "'linear_velocities' and 'angular_velocities'");
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RigidBody.setVelocities");
    const auto count = _resolveIndexedSize(indices);
    if (count == 0)
    {
        return;
    }
    const auto query = _resolveIndexedQuery(indices);
    std::vector<interfaces::AttributeWrite> writes;
    const array::Shape shape({ count, int64_t{ 3 } });
    const auto fit = [&](const array::Array& values)
    { return values.size() == shape.size() ? values.reshape(shape) : values.broadcastTo(shape); };
    if (linearVelocities)
    {
        writes.push_back({ query, g_kLinearVelocity, fit(*linearVelocities) });
    }
    if (angularVelocities)
    {
        auto degrees = angularVelocities->toDtype(array::Dtype::Float32()) * g_kRadiansToDegrees;
        writes.push_back({ query, g_kAngularVelocity, fit(degrees) });
    }
    if (writes.empty())
    {
        return;
    }
    auto result = m_dataInterface->writeBatch(writes);
    if (result || !interfaces::details::allowsScalarFallback(result.getError()))
    {
        isaacsim::client::utils::take(std::move(result));
        return;
    }
    for (const auto& write : writes)
    {
        setAttributeValues(write.attribute, std::get<array::Array>(write.values.getStorage()), indices);
    }
}

std::tuple<array::Array, array::Array> RigidBody::getVelocities(const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RigidBody.getVelocities");
    auto query = _resolveIndexedQuery(indices);
    const auto& paths = *interfaces::details::QueryAccess::pathList(query);
    if (paths.empty())
    {
        const array::Shape shape({ 0, 3 });
        return { array::empty(shape, array::Dtype::Float32()), array::empty(shape, array::Dtype::Float32()) };
    }
    // The dense context read accepts distinct paths. Gather repeated rows from the same snapshot.
    std::vector<std::string> distinct;
    const auto rows = interfaces::details::QueryAccess::uniquePathRows(paths, distinct);
    if (!rows.empty())
    {
        query = interfaces::Query(std::move(distinct));
    }
    const std::vector<std::string> fields{ g_kLinearVelocity, g_kAngularVelocity };
    auto batch = m_dataInterface->readBatch(query, fields);
    std::vector<array::Array> columns;
    if (!batch && (interfaces::details::allowsScalarFallback(batch.getError()) ||
                   interfaces::details::getAbsence(batch.getError()) == interfaces::details::Absence::eAttribute))
    {
        // A context's individual reads can also supply schema defaults for unauthored velocity components.
        for (const auto& field : fields)
        {
            auto values = isaacsim::client::utils::take(m_dataInterface->read(query, field));
            columns.push_back(std::get<array::Array>(std::move(values.getStorage())));
        }
    }
    else
    {
        for (auto& values : batch.getValue())
        {
            columns.push_back(std::get<array::Array>(std::move(values.getStorage())));
        }
    }
    if (!rows.empty())
    {
        for (auto& column : columns)
        {
            column = array::take(column, rows, 0);
        }
    }
    return { std::move(columns.at(0)), columns.at(1).toDtype(array::Dtype::Float32()) * g_kDegreesToRadians };
}

std::tuple<array::Array, array::Array> RigidBody::getAccelerations(const std::optional<array::Array>& indices) const
{
    return details::readSplitField(*this, "accelerations", { 6 }, 3, indices);
}

array::Array RigidBody::getMasses(const std::optional<array::Array>& indices, bool inverse) const
{
    return std::get<array::Array>(
        this->getAttributeValues(inverse ? "rigid-body:inv-masses" : "rigid-body:masses", indices));
}

void RigidBody::setMasses(const array::Array& masses, const std::optional<array::Array>& indices) const
{
    setAttributeValues("rigid-body:masses", masses, indices);
}

array::Array RigidBody::getDensities(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("rigid-body:densities", indices));
}

void RigidBody::setDensities(const array::Array& densities, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("rigid-body:densities", densities, indices);
}

array::Array RigidBody::getSleepThresholds(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("physxRigidBody:sleepThreshold", indices));
}

void RigidBody::setSleepThresholds(const array::Array& thresholds, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("physxRigidBody:sleepThreshold", thresholds, indices);
}

void RigidBody::setEnabledRigidBodies(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("physics:rigidBodyEnabled", enabled, indices);
}

array::Array RigidBody::getEnabledRigidBodies(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("physics:rigidBodyEnabled", indices));
}

void RigidBody::setEnabledGravities(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("physxRigidBody:disableGravity", array::logicalNot(enabled), indices);
}

array::Array RigidBody::getEnabledGravities(const std::optional<array::Array>& indices) const
{
    auto disabled = std::get<array::Array>(this->getAttributeValues("physxRigidBody:disableGravity", indices));
    return array::logicalNot(disabled);
}

array::Array RigidBody::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    // A rigid body is a transformable prim carrying the Rigid Body API.
    const isaacsim::client::prims::Prim prims(context, paths);
    return prims.isA("Xformable") && prims.hasApi("PhysicsRigidBodyAPI");
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
