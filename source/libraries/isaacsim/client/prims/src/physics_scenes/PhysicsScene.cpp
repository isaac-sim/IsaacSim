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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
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

/** @brief Standard gravity, in meters per second squared. */
constexpr double g_kStandardGravity = 9.81;

/** @brief Returns the unit vector pointing down for a stage with the given up axis. */
std::array<float, 3> downDirection(const std::string& upAxis)
{
    return upAxis == "Y" ? std::array<float, 3>{ 0.0f, -1.0f, 0.0f } : std::array<float, 3>{ 0.0f, 0.0f, -1.0f };
}

/** @brief Builds a float32 array of shape @c (N, columnCount) from row-major values, keeping two dimensions if empty.
 */
array::Array toRows(const std::vector<float>& values, int64_t columnCount)
{
    return array::Array(values).reshape({ -1, columnCount });
}

} // namespace

PhysicsScene::PhysicsScene(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, "PhysicsScene")
{
}

PhysicsScene PhysicsScene::define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    PhysicsScene scenes(context, _definePrims(context, paths, "PhysicsScene"));
    // The solver-agnostic settings exposed by this class are declared by the Newton scene schema.
    scenes.applyApi("NewtonSceneAPI");
    return scenes;
}

array::Array PhysicsScene::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("PhysicsScene");
}

std::vector<std::string> PhysicsScene::getPhysicsScenePaths(const std::shared_ptr<interfaces::IContext>& context)
{
    // Traversing from the pseudo-root reports physics scenes nested at any depth.
    std::vector<std::string> paths = utils::findMatchingPrimPaths(context, "/", /*traverse=*/true);
    paths.erase(std::remove(paths.begin(), paths.end(), "/"), paths.end());
    if (paths.empty())
    {
        return paths;
    }

    const std::vector<bool> isPhysicsScene =
        Prim(context, paths, /*resolvePaths=*/false).isA("PhysicsScene").flatten().get<std::vector<bool>>();
    std::vector<std::string> physicsScenePaths;
    for (std::size_t i = 0; i < paths.size(); ++i)
    {
        if (isPhysicsScene[i])
        {
            physicsScenePaths.push_back(std::move(paths[i]));
        }
    }
    return physicsScenePaths;
}

void PhysicsScene::setGravities(const array::Array& gravities, const std::optional<array::Array>& indices) const
{
    // One gravity vector per row; a single row is broadcast by the context to every selected prim.
    const std::vector<float> values = gravities.reshape({ -1, 3 }).flatten().get<std::vector<float>>();
    const size_t rowCount = values.size() / 3;
    const std::array<float, 3> down = downDirection(this->getStage().getUpAxis());

    std::vector<float> magnitudes;
    std::vector<float> directions;
    magnitudes.reserve(rowCount);
    directions.reserve(3 * rowCount);
    for (size_t i = 0; i < rowCount; ++i)
    {
        const float x = values[3 * i];
        const float y = values[3 * i + 1];
        const float z = values[3 * i + 2];
        const float length = std::sqrt(x * x + y * y + z * z);
        // The magnitude attribute is expressed in the stage's own distance unit, so the vector needs
        // no conversion. A negative magnitude would read back as a request for earth gravity, which
        // the non-negative length can never produce.
        magnitudes.push_back(length);
        // A zero-length vector carries no direction; keep the stage's down direction so that a later
        // magnitude change resolves to a sensible gravity.
        const std::array<float, 3> direction =
            length > 0.0f ? std::array<float, 3>{ x / length, y / length, z / length } : down;
        directions.insert(directions.end(), direction.begin(), direction.end());
    }

    this->setAttributeValues("physics:gravityMagnitude", toRows(magnitudes, 1), indices);
    this->setAttributeValues("physics:gravityDirection", toRows(directions, 3), indices);
}

array::Array PhysicsScene::getGravities(const std::optional<array::Array>& indices) const
{
    const std::vector<float> magnitudes =
        details::readArray(*this, "physics:gravityMagnitude", indices).flatten().get<std::vector<float>>();
    const std::vector<float> directions =
        details::readArray(*this, "physics:gravityDirection", indices).flatten().get<std::vector<float>>();

    const double metersPerUnit = std::get<0>(this->getStage().getUnits());
    const std::array<float, 3> down = downDirection(this->getStage().getUpAxis());

    std::vector<float> gravities;
    gravities.reserve(3 * magnitudes.size());
    for (std::size_t i = 0; i < magnitudes.size(); ++i)
    {
        const float x = directions[3 * i];
        const float y = directions[3 * i + 1];
        const float z = directions[3 * i + 2];
        const float length = std::sqrt(x * x + y * y + z * z);
        // USD defines the two sentinels independently: a zero direction is a request for the stage's
        // down direction, and a negative magnitude (the -inf default included) is a request for earth
        // gravity, expressed in stage units regardless of how the stage is scaled.
        const std::array<float, 3> direction =
            length > 0.0f ? std::array<float, 3>{ x / length, y / length, z / length } : down;
        const float magnitude =
            magnitudes[i] < 0.0f ? static_cast<float>(g_kStandardGravity / metersPerUnit) : magnitudes[i];
        for (const float component : direction)
        {
            gravities.push_back(component * magnitude);
        }
    }
    return toRows(gravities, 3);
}

void PhysicsScene::setDeltaTimes(const array::Array& deltaTimes, const std::optional<array::Array>& indices) const
{
    details::validateDeltaTimes(deltaTimes);
    this->setTimeStepsPerSecond(details::deltaTimesToTimeStepsPerSecond(deltaTimes), indices);
}

array::Array PhysicsScene::getDeltaTimes(const std::optional<array::Array>& indices) const
{
    return details::timeStepsPerSecondToDeltaTimes(this->getTimeStepsPerSecond(indices));
}

void PhysicsScene::setTimeStepsPerSecond(const array::Array& timeStepsPerSecond,
                                         const std::optional<array::Array>& indices) const
{
    details::validateTimeStepsPerSecond(timeStepsPerSecond);
    this->setAttributeValues("newton:timeStepsPerSecond", timeStepsPerSecond, indices);
}

array::Array PhysicsScene::getTimeStepsPerSecond(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "newton:timeStepsPerSecond", indices);
}

void PhysicsScene::setEnabledGravities(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("newton:gravityEnabled", enabled, indices);
}

array::Array PhysicsScene::getEnabledGravities(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "newton:gravityEnabled", indices);
}

void PhysicsScene::setMaxSolverIterations(const array::Array& iterations, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("newton:maxSolverIterations", iterations, indices);
}

array::Array PhysicsScene::getMaxSolverIterations(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "newton:maxSolverIterations", indices);
}

} // namespace physics_scenes
} // namespace prims
} // namespace client
} // namespace isaacsim
