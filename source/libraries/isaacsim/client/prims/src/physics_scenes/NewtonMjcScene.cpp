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

#include <isaacsim/client/prims/physics_scenes/NewtonMjcScene.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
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

constexpr const char* g_kMjcSceneApi = "MjcSceneAPI";

} // namespace

NewtonMjcScene::NewtonMjcScene(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : PhysicsScene(std::move(context), paths)
{
}

NewtonMjcScene NewtonMjcScene::define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    NewtonMjcScene scenes(context, PhysicsScene::define(context, paths).paths());
    scenes.applyApi(g_kMjcSceneApi);
    return scenes;
}

void NewtonMjcScene::setDeltaTimes(const array::Array& deltaTimes, const std::optional<array::Array>& indices) const
{
    // Validates the delta times and keeps the solver-agnostic step frequency in sync.
    PhysicsScene::setDeltaTimes(deltaTimes, indices);
    this->setAttributeValues("mjc:option:timestep", deltaTimes, indices);
}

array::Array NewtonMjcScene::getDeltaTimes(const std::optional<array::Array>& indices) const
{
    // 'define' applies the MuJoCo schema to every defined prim; wrapped prims that lack it fall back to the
    // solver-agnostic attribute, which requires the Newton scene schema instead.
    if (!details::allHaveApi(*this, g_kMjcSceneApi, indices))
    {
        return PhysicsScene::getDeltaTimes(indices);
    }
    return details::readArray(*this, "mjc:option:timestep", indices);
}

void NewtonMjcScene::setTimeStepsPerSecond(const array::Array& timeStepsPerSecond,
                                           const std::optional<array::Array>& indices) const
{
    // Validates the frequencies and keeps the solver-agnostic step frequency in sync.
    PhysicsScene::setTimeStepsPerSecond(timeStepsPerSecond, indices);
    // The MuJoCo delta time is a duration, so it holds the reciprocal of the frequency.
    this->setAttributeValues("mjc:option:timestep", details::timeStepsPerSecondToDeltaTimes(timeStepsPerSecond), indices);
}

array::Array NewtonMjcScene::getTimeStepsPerSecond(const std::optional<array::Array>& indices) const
{
    if (!details::allHaveApi(*this, g_kMjcSceneApi, indices))
    {
        return PhysicsScene::getTimeStepsPerSecond(indices);
    }
    return details::deltaTimesToTimeStepsPerSecond(details::readArray(*this, "mjc:option:timestep", indices));
}

void NewtonMjcScene::setMaxSolverIterations(const array::Array& iterations, const std::optional<array::Array>& indices) const
{
    for (const double count : iterations.flatten().get<std::vector<double>>())
    {
        if (!(count >= 0.0) || std::floor(count) != count)
        {
            throw std::invalid_argument(
                "Each value of 'iterations' must be a non-negative integer for the MuJoCo solver, which has no "
                "solver-default value, got " +
                std::to_string(count));
        }
    }
    // Keeps the solver-agnostic iteration count in sync.
    PhysicsScene::setMaxSolverIterations(iterations, indices);
    this->setAttributeValues("mjc:option:iterations", iterations, indices);
}

array::Array NewtonMjcScene::getMaxSolverIterations(const std::optional<array::Array>& indices) const
{
    if (!details::allHaveApi(*this, g_kMjcSceneApi, indices))
    {
        return PhysicsScene::getMaxSolverIterations(indices);
    }
    return details::readArray(*this, "mjc:option:iterations", indices);
}

void NewtonMjcScene::setIntegrators(const std::variant<std::string, std::vector<std::string>>& integrators,
                                    const std::optional<array::Array>& indices) const
{
    details::writeTokens(*this, "mjc:option:integrator", integrators, { "euler", "rk4", "implicit", "implicitfast" },
                         "integrators", indices);
}

std::vector<std::string> NewtonMjcScene::getIntegrators(const std::optional<array::Array>& indices) const
{
    return details::readTokens(*this, "mjc:option:integrator", indices);
}

void NewtonMjcScene::setSolvers(const std::variant<std::string, std::vector<std::string>>& solvers,
                                const std::optional<array::Array>& indices) const
{
    details::writeTokens(*this, "mjc:option:solver", solvers, { "pgs", "cg", "newton" }, "solvers", indices);
}

std::vector<std::string> NewtonMjcScene::getSolvers(const std::optional<array::Array>& indices) const
{
    return details::readTokens(*this, "mjc:option:solver", indices);
}

void NewtonMjcScene::setCones(const std::variant<std::string, std::vector<std::string>>& cones,
                              const std::optional<array::Array>& indices) const
{
    details::writeTokens(*this, "mjc:option:cone", cones, { "pyramidal", "elliptic" }, "cones", indices);
}

std::vector<std::string> NewtonMjcScene::getCones(const std::optional<array::Array>& indices) const
{
    return details::readTokens(*this, "mjc:option:cone", indices);
}

void NewtonMjcScene::setJacobians(const std::variant<std::string, std::vector<std::string>>& jacobians,
                                  const std::optional<array::Array>& indices) const
{
    details::writeTokens(*this, "mjc:option:jacobian", jacobians, { "auto", "dense", "sparse" }, "jacobians", indices);
}

std::vector<std::string> NewtonMjcScene::getJacobians(const std::optional<array::Array>& indices) const
{
    return details::readTokens(*this, "mjc:option:jacobian", indices);
}

void NewtonMjcScene::setTolerances(const array::Array& tolerances, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("mjc:option:tolerance", tolerances, indices);
}

array::Array NewtonMjcScene::getTolerances(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "mjc:option:tolerance", indices);
}

void NewtonMjcScene::setImpedanceRatios(const array::Array& impedanceRatios,
                                        const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("mjc:option:impratio", impedanceRatios, indices);
}

array::Array NewtonMjcScene::getImpedanceRatios(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "mjc:option:impratio", indices);
}

void NewtonMjcScene::setWinds(const array::Array& winds, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("mjc:option:wind", winds, indices);
}

array::Array NewtonMjcScene::getWinds(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "mjc:option:wind", indices);
}

void NewtonMjcScene::setMediumDensities(const array::Array& mediumDensities,
                                        const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("mjc:option:density", mediumDensities, indices);
}

array::Array NewtonMjcScene::getMediumDensities(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "mjc:option:density", indices);
}

void NewtonMjcScene::setMediumViscosities(const array::Array& mediumViscosities,
                                          const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("mjc:option:viscosity", mediumViscosities, indices);
}

array::Array NewtonMjcScene::getMediumViscosities(const std::optional<array::Array>& indices) const
{
    return details::readArray(*this, "mjc:option:viscosity", indices);
}

} // namespace physics_scenes
} // namespace prims
} // namespace client
} // namespace isaacsim
