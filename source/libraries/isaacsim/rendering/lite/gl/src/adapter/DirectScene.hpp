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

#pragma once

#include <ovstage/ovstage.h>

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

struct LiteGlRenderer;

namespace ovr::scene
{
class TransformState;
class VisibilityState;
} // namespace ovr::scene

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

class SceneMirror;

/**
 * @brief lite.gl's resident meshes and lights bound to the provider core's transform graph, for direct publication.
 * @details The core publishes physics journals and transform-only steps without touching the scene source when its
 * renderer is bound to the core's TransformState. A seed binds each resident mesh and light to its node in one
 * graph generation; a publication then sends the nodes' worlds to lite.gl's indexed transform update. A mesh the mirror
 * expands from a native instance is bound to its instance proxy's node, whose world the mirror also takes. Lights and
 * domes lite.gl cannot re-pose that way (domes and unsupported light types) must keep the world the private stage
 * holds. Not thread safe.
 */
class DirectBindings
{
public:
    /** @brief Forget the seed, so the core refuses direct publication until the next seed. */
    void reset();

    /**
     * @brief Record the visibility the core resolved for @p transforms' generation; null is ignored.
     * @details The core passes visibility only when it resolves it, so the seed keeps the latest copy.
     */
    void noteVisibility(const ovr::scene::TransformState* transforms, const ovr::scene::VisibilityState* visibility);

    /**
     * @brief Bind lite.gl's resident scene, rendered at @p privateOrdinal, to @p transforms.
     * @details Refuses, leaving no seed, when the mirror does not support direct transforms, a mesh or light path has
     * no node, a light lies below a native instance, or no visibility is known for this generation. Call on
     * the worker after a successful render.
     * @return Whether the seed succeeded.
     */
    bool seed(LiteGlRenderer* gl,
              const ovr::scene::TransformState& transforms,
              const SceneMirror& mirror,
              ovstage_ordinal_t privateOrdinal);

    /** @brief The private ordinal lite.gl's resident scene was seeded at. */
    ovstage_ordinal_t getPrivateOrdinal() const
    {
        return m_privateOrdinal;
    }

    /** @brief Revision of the consumer path set; 0 when there is no seed. */
    uint64_t getRevision() const
    {
        return m_seeded ? m_revision : 0;
    }

    /** @brief Whether the seed was taken against graph @p generation. */
    bool isReady(uint64_t generation) const
    {
        return m_seeded && m_generation == generation;
    }

    /** @brief Whether every light lite.gl cannot re-pose keeps, in @p transforms, the world the private stage holds. */
    bool lightsReady(const ovr::scene::TransformState& transforms, const SceneMirror& mirror) const;

    /** @brief Visit every path whose world lite.gl consumes; false when there is no seed. */
    bool visitConsumers(void (*visit)(void*, const char*), void* user) const;

    /**
     * @brief Send the worlds of the bound nodes to lite.gl at the seeded private ordinal; call on the worker.
     * @param[in] changed Nodes whose worlds changed; used only when @p complete.
     * @param[in] complete Whether @p changed lists every changed node.
     * @throws std::runtime_error When a mesh's visibility or a fixed light's world changed, or lite.gl refuses the
     * update.
     */
    void publish(LiteGlRenderer* gl,
                 const ovr::scene::TransformState& transforms,
                 const ovr::scene::VisibilityState& visibility,
                 std::span<const uint32_t> changed,
                 bool complete,
                 const SceneMirror& mirror);

private:
    /** @brief A resident mesh or light and its node. */
    struct Binding
    {
        uint32_t node = 0;
        int32_t index = 0;
        bool visible = true; ///< For meshes: the visibility the seed took.
    };
    /** @brief A light lite.gl cannot re-pose, and its node. */
    struct FixedLight
    {
        uint32_t node = 0;
        std::string path;
    };

    bool m_seeded = false;
    uint64_t m_generation = 0;
    ovstage_ordinal_t m_privateOrdinal = 0;
    uint64_t m_revision = 1;
    std::vector<Binding> m_meshes;
    std::vector<Binding> m_lights;
    std::vector<FixedLight> m_fixedLights;
    /** @brief For each node, the indices into m_meshes (non-negative) or m_lights (as -1 - index). */
    std::vector<std::vector<int32_t>> m_byNode;
    std::vector<std::string> m_consumers;
    std::vector<uint8_t> m_visibility;
    uint64_t m_visibilityGeneration = 0;
    bool m_visibilityKnown = false;
    std::vector<int32_t> m_meshIndices;
    std::vector<double> m_meshWorlds;
    std::vector<int32_t> m_lightIndices;
    std::vector<double> m_lightWorlds;
};

} // namespace adapter
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
