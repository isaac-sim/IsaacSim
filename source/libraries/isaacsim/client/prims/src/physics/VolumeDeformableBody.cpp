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

#include <isaacsim/client/prims/physics/DeformableBody.hpp>
#include <isaacsim/client/prims/physics/VolumeDeformableBody.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{

namespace
{

// Physics engine buffers specific to volume deformable bodies.
constexpr std::string_view g_kCollisionElementIndices = "collision-element-indices";
// Each node holds its target position followed by a flag that is 1 for a dynamic node and 0 for a kinematic one.
constexpr std::string_view g_kKinematicTargets = "sim-kinematic-targets";

} // namespace

VolumeDeformableBody::VolumeDeformableBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : DeformableBody(std::move(context), paths, Kind::eVolume)
{
}

VolumeDeformableBody VolumeDeformableBody::apply(const std::shared_ptr<interfaces::IContext>& context,
                                                 const interfaces::Paths& paths)
{
    VolumeDeformableBody bodies(context, paths);
    bodies._applyDeformableSchemas();
    return bodies;
}

array::Array VolumeDeformableBody::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                             const interfaces::Paths& paths)
{
    return _areOfType(context, paths, Kind::eVolume);
}

array::Array VolumeDeformableBody::getCollisionElementIndices(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues(std::string(g_kCollisionElementIndices), indices));
}

std::tuple<array::Array, array::Array> VolumeDeformableBody::getNodalKinematicPositionTargets(
    const std::optional<array::Array>& indices) const
{
    auto [positions, dynamic] = details::readSplitField(*this, g_kKinematicTargets, { -1, 4 }, 3, indices);
    return { positions, array::logicalNot(dynamic) };
}

void VolumeDeformableBody::setNodalKinematicPositionTargets(const std::optional<array::Array>& positions,
                                                            const std::optional<array::Array>& enabled,
                                                            const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ positions.has_value(), enabled.has_value() }, "'positions' and 'enabled'");
    std::optional<array::Array> dynamic;
    if (enabled.has_value())
    {
        dynamic = array::logicalNot(*enabled);
    }
    details::writeSplitField(*this, g_kKinematicTargets, { -1, 4 }, 3, positions, dynamic, indices);
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
