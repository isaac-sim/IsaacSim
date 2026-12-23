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

#include "OvPhysxEntityTypeResolver.hpp"

#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/logging/details/LogMacros.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics_engines/runtime/PathResolution.hpp>
#include <isaacsim/physics_engines/runtime/SchemaQuery.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace
{

const isaacsim::common::logging::Logger g_kLogger("isaacsim.physics_engines.physx");

/**
 * @brief API schemas that every prim of a selection must have for an entity type to wrap it.
 */
struct EntityTypeRule
{
    std::string entityType;
    std::vector<std::string> schemas;
    /** @brief Whether the entity type's view takes a single pattern. */
    bool singlePattern;
};

const std::vector<EntityTypeRule>& getEntityTypeRules()
{
    static const std::vector<EntityTypeRule> s_kRules{
        { "rigid-body", { "PhysicsRigidBodyAPI" }, false },
        { "rigid-contact", { "PhysxContactReportAPI" }, false },
        { "volume-deformable-body", { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI" }, false },
        { "surface-deformable-body", { "OmniPhysicsDeformableBodyAPI", "OmniPhysicsSurfaceDeformableSimAPI" }, false },
        { "deformable-material", { "OmniPhysicsDeformableMaterialAPI" }, false },
        { "sdf-shape", { "PhysicsCollisionAPI", "PhysxSDFMeshCollisionAPI" }, true },
    };
    return s_kRules;
}

/**
 * @brief Warns about the prims of an articulation selection that do not have IsaacRobotAPI applied.
 * @details Such a prim or one of its descendants is an articulation root, but it may be a parent of the articulation
 * instead of the articulation itself.
 */
void warnPrimsWithoutRobotSchema(ovstage_instance_t* stage, const std::vector<std::string>& paths)
{
    const std::vector<bool> robots =
        runtime::haveAppliedSchemas(stage, paths, { "IsaacRobotAPI" }).get<std::vector<bool>>();
    std::string listedPaths;
    for (size_t index = 0; index < paths.size(); ++index)
    {
        if (!robots[index])
        {
            listedPaths += (listedPaths.empty() ? "'" : ", '") + paths[index] + "'";
        }
    }
    if (listedPaths.empty())
    {
        return;
    }
    ISAACSIM_LOG_WARN(
        g_kLogger,
        "No IsaacRobotAPI found on {}. Each of these prims, with its descendants, holds exactly one "
        "PhysicsArticulationRootAPI prim, so the selection is reported as an articulation, but it may not wrap one",
        listedPaths);
}

/**
 * @brief Reports whether each prim, together with its descendants, holds exactly one articulation root.
 * @details Warns about the prims without IsaacRobotAPI when the selection is an articulation.
 */
bool isArticulationSelection(ovstage_instance_t* stage, const std::vector<std::string>& paths)
{
    const std::vector<int64_t> rootCounts =
        runtime::countAppliedSchemasInPrimRange(stage, paths, { "PhysicsArticulationRootAPI" }).get<std::vector<int64_t>>();
    if (!std::all_of(rootCounts.begin(), rootCounts.end(), [](int64_t rootCount) { return rootCount == 1; }))
    {
        return false;
    }
    warnPrimsWithoutRobotSchema(stage, paths);
    return true;
}

} // namespace

std::vector<isaacsim::physics::registration::EntitySchemaRule> getOvPhysxEntitySchemaRules()
{
    std::vector<isaacsim::physics::registration::EntitySchemaRule> rules{ { "articulation",
                                                                            { "PhysicsArticulationRootAPI" } } };
    for (const auto& rule : getEntityTypeRules())
    {
        rules.push_back({ rule.entityType, rule.schemas });
    }
    return rules;
}

std::vector<std::string> resolveOvPhysxEntityTypes(ovstage_instance_t* stage, const std::vector<std::string>& paths)
{
    if (!stage)
    {
        return {};
    }
    // A prim that several paths select is checked once, so that a selection that every prim matches takes one query.
    std::vector<std::string> resolved = std::get<0>(runtime::resolvePaths(stage, paths, false));
    std::sort(resolved.begin(), resolved.end());
    resolved.erase(std::unique(resolved.begin(), resolved.end()), resolved.end());
    if (resolved.empty())
    {
        return {};
    }

    std::vector<std::string> entityTypes;
    if (isArticulationSelection(stage, resolved))
    {
        entityTypes.emplace_back("articulation");
    }
    for (const EntityTypeRule& rule : getEntityTypeRules())
    {
        // The factory rejects several paths for a single-pattern view, so the rule follows the input, not the
        // resolved prims.
        if (rule.singlePattern && paths.size() != 1)
        {
            continue;
        }
        if (common::array::all(runtime::haveAppliedSchemas(stage, resolved, rule.schemas)).item<bool>())
        {
            entityTypes.push_back(rule.entityType);
        }
    }
    return entityTypes;
}

std::vector<std::vector<std::string>> resolveOvPhysxEntityTypesByPath(ovstage_instance_t* stage,
                                                                      const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "physx.resolveEntityTypesByPath");

    std::vector<std::vector<std::string>> rows(paths.size());
    if (!stage || paths.empty())
    {
        return rows;
    }
    const auto roots =
        runtime::countAppliedSchemasInPrimRange(stage, paths, { "PhysicsArticulationRootAPI" }).get<std::vector<int64_t>>();
    std::vector<std::string> articulations;
    for (size_t row = 0; row < paths.size(); ++row)
    {
        if (roots[row] == 1)
        {
            rows[row].push_back("articulation");
            articulations.push_back(paths[row]);
        }
    }
    if (!articulations.empty())
    {
        // One warning for the whole batch, as resolveOvPhysxEntityTypes() gives for one selection.
        warnPrimsWithoutRobotSchema(stage, articulations);
    }
    for (const auto& rule : getEntityTypeRules())
    {
        const auto matches = runtime::haveAppliedSchemas(stage, paths, rule.schemas).get<std::vector<bool>>();
        for (size_t row = 0; row < paths.size(); ++row)
        {
            if (matches[row])
            {
                rows[row].push_back(rule.entityType);
            }
        }
    }
    return rows;
}

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
