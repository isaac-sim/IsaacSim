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

// Direct publication for lite.gl, as the provider core's renderer contract describes it (renderer_adapter.cpp of the
// patched renderer source: ovr_set_direct_scene, ovr_direct_scene_ready, ovr_publish_direct_scene and the world
// consumer visitors).

#include "DirectScene.hpp"

#include "SceneMirror.hpp"
#include "details/LiteGl.h"

#include <provider/scene/transform_state.h>
#include <provider/scene/visibility_state.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace adapter
{

using ovr::scene::TransformState;

void DirectBindings::reset()
{
    m_seeded = false;
}

void DirectBindings::noteVisibility(const TransformState* transforms, const ovr::scene::VisibilityState* visibility)
{
    if (!transforms || !visibility || visibility->generation() != transforms->generation() ||
        visibility->size() != transforms->size())
    {
        return;
    }
    m_visibility.resize(visibility->size());
    for (size_t node = 0; node < visibility->size(); ++node)
    {
        m_visibility[node] = visibility->visible(static_cast<TransformState::NodeId>(node)) ? 1 : 0;
    }
    m_visibilityGeneration = visibility->generation();
    m_visibilityKnown = true;
}

bool DirectBindings::seed(LiteGlRenderer* gl,
                          const TransformState& transforms,
                          const SceneMirror& mirror,
                          ovstage_ordinal_t privateOrdinal)
{
    m_seeded = false;
    if (!mirror.supportsDirectTransforms() || !m_visibilityKnown || m_visibilityGeneration != transforms.generation() ||
        m_visibility.size() != transforms.size())
    {
        return false;
    }
    if (!liteGlCanApplyTransformBatch(gl))
    {
        return false;
    }
    const int32_t meshCount = liteGlGetMeshCount(gl);
    const int32_t lightCount = liteGlGetLightCount(gl);
    if (meshCount < 0 || lightCount < 0)
    {
        return false;
    }
    std::vector<Binding> meshes;
    std::vector<Binding> lights;
    std::vector<FixedLight> fixedLights;
    std::set<std::string> consumers;
    const auto& placements = mirror.getPlacements();
    meshes.reserve(static_cast<size_t>(meshCount));
    for (int32_t index = 0; index < meshCount; ++index)
    {
        LiteGlMeshView mesh{};
        if (liteGlGetMeshView(gl, index, &mesh).status != 0 || !mesh.path)
        {
            return false;
        }
        const auto node = transforms.id(mesh.path);
        if (node == TransformState::noParent)
        {
            return false;
        }
        // A mesh the mirror expands from a native instance has its proxy's node. The mirror takes the same world: the
        // graph's, or the proxy world OVStage derives, from which the graph's node is resolved.
        meshes.push_back({ static_cast<uint32_t>(node), index, m_visibility[node] != 0 });
        consumers.insert(mesh.path);
    }
    std::set<std::string> resident;
    for (int32_t index = 0; index < lightCount; ++index)
    {
        const char* path = nullptr;
        if (liteGlGetLightPath(gl, index, &path).status != 0 || !path)
        {
            return false;
        }
        const auto node = transforms.id(path);
        // A light the mirror expands from a native instance would need its placement; a scene build poses it. (Today
        // the core's graph has no node for such a light, so the node check alone refuses it.)
        if (node == TransformState::noParent || placements.count(path))
        {
            return false;
        }
        lights.push_back({ static_cast<uint32_t>(node), index, true });
        resident.insert(path);
        consumers.insert(path);
    }
    // Domes and light types lite.gl does not draw as lights are posed only by a scene build or a mirror refresh.
    for (const auto& path : mirror.getLightPaths())
    {
        if (resident.count(path))
        {
            continue;
        }
        const auto node = transforms.id(path);
        if (node == TransformState::noParent || placements.count(path) || !mirror.findWorld(path))
        {
            return false;
        }
        fixedLights.push_back({ static_cast<uint32_t>(node), path });
        consumers.insert(path);
    }

    std::vector<std::vector<int32_t>> byNode(transforms.size());
    for (size_t index = 0; index < meshes.size(); ++index)
    {
        byNode[meshes[index].node].push_back(static_cast<int32_t>(index));
    }
    for (size_t index = 0; index < lights.size(); ++index)
    {
        byNode[lights[index].node].push_back(-1 - static_cast<int32_t>(index));
    }
    std::vector<std::string> paths(consumers.begin(), consumers.end());
    if (paths != m_consumers)
    {
        ++m_revision;
        m_consumers = std::move(paths);
    }
    m_meshes = std::move(meshes);
    m_lights = std::move(lights);
    m_fixedLights = std::move(fixedLights);
    m_byNode = std::move(byNode);
    m_generation = transforms.generation();
    m_privateOrdinal = privateOrdinal;
    m_seeded = true;
    return true;
}

bool DirectBindings::lightsReady(const TransformState& transforms, const SceneMirror& mirror) const
{
    if (!m_seeded || transforms.generation() != m_generation)
    {
        return false;
    }
    return std::all_of(m_fixedLights.begin(), m_fixedLights.end(),
                       [&](const FixedLight& light)
                       {
                           const auto* held = mirror.findWorld(light.path);
                           return held && light.node < transforms.size() && transforms.world(light.node) == *held;
                       });
}

bool DirectBindings::visitConsumers(void (*visit)(void*, const char*), void* user) const
{
    if (!m_seeded || !visit)
    {
        return false;
    }
    for (const auto& path : m_consumers)
    {
        visit(user, path.c_str());
    }
    return true;
}

void DirectBindings::publish(LiteGlRenderer* gl,
                             const TransformState& transforms,
                             const ovr::scene::VisibilityState& visibility,
                             std::span<const uint32_t> changed,
                             bool complete,
                             const SceneMirror& mirror)
{
    if (!isReady(transforms.generation()) || transforms.size() != m_byNode.size() ||
        visibility.size() != transforms.size())
    {
        throw std::runtime_error("the direct bindings do not match the transform graph");
    }
    if (!lightsReady(transforms, mirror))
    {
        throw std::runtime_error("a dome or undrawn light moved, which only a scene build can apply");
    }
    m_meshIndices.clear();
    m_meshWorlds.clear();
    m_lightIndices.clear();
    m_lightWorlds.clear();
    const auto add = [&](uint32_t node)
    {
        if (node >= m_byNode.size())
        {
            return;
        }
        const auto& world = transforms.world(static_cast<TransformState::NodeId>(node));
        for (const int32_t entry : m_byNode[node])
        {
            if (entry >= 0)
            {
                const auto& mesh = m_meshes[static_cast<size_t>(entry)];
                if (visibility.visible(static_cast<TransformState::NodeId>(mesh.node)) != mesh.visible)
                {
                    throw std::runtime_error("a mesh changed its visibility, which only a scene build can apply");
                }
                m_meshIndices.push_back(mesh.index);
                m_meshWorlds.insert(m_meshWorlds.end(), world.begin(), world.end());
            }
            else
            {
                m_lightIndices.push_back(m_lights[static_cast<size_t>(-1 - entry)].index);
                m_lightWorlds.insert(m_lightWorlds.end(), world.begin(), world.end());
            }
        }
    };
    if (complete)
    {
        for (const uint32_t node : changed)
        {
            add(node);
        }
    }
    else
    {
        for (uint32_t node = 0; node < m_byNode.size(); ++node)
        {
            add(node);
        }
    }
    const LiteGlResult result = liteGlRefreshTransformBatch(
        gl, m_privateOrdinal, m_meshIndices.data(), m_meshWorlds.data(), m_meshIndices.size(), m_lightIndices.data(),
        m_lightWorlds.data(), m_lightIndices.size());
    if (result.status != 0)
    {
        const ovx_string_t error = liteGlGetLastError();
        throw std::runtime_error(std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
    }
}

} // namespace adapter
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
