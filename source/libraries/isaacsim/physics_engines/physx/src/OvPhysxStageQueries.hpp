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

#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{

/**
 * @brief Attribute tokens of one path dictionary that pose publication and kinematic input read and write.
 */
struct StageAttributeTokens
{
    /** @brief Local transform, `omni:xform`. */
    ovx_token_t local{ OVX_INVALID_TOKEN };
    /** @brief Derived world matrix, `omni:fabric:worldMatrix`. */
    ovx_token_t world{ OVX_INVALID_TOKEN };
    /** @brief Authored world matrix alias, `worldMatrix`. */
    ovx_token_t worldAlias{ OVX_INVALID_TOKEN };
};

/**
 * @brief OVStage queries over exact prim path lists, and attribute tokens, that one attachment reuses across steps.
 * @details A query is looked up by its exact paths in order, so a publication whose rows changed misses and gets a new
 * query. Path ids are interned per dictionary and a query names prims by path, so OVPhysX object changes that keep
 * the rows keep the query valid. The cache serves one attached stage: clear() releases every query and must run
 * before that stage is detached, so the next attachment starts empty. Not thread-safe; publication and kinematic input
 * run on the thread that owns the engine.
 */
class StageQueryCache
{
public:
    /** @brief Most queries kept; the least recently used one is released to make room. */
    static constexpr size_t s_kCapacity = 8;

    StageQueryCache() = default;
    StageQueryCache(const StageQueryCache&) = delete;
    StageQueryCache& operator=(const StageQueryCache&) = delete;

    ~StageQueryCache()
    {
        clear();
    }

    /**
     * @brief A cached query and the path list it was built from.
     */
    struct Query
    {
        /** @brief Query over exactly the requested paths, or OVSTAGE_INVALID_QUERY_HANDLE on failure. */
        ovstage_query_handle_t query{ OVSTAGE_INVALID_QUERY_HANDLE };
        /** @brief The cache's path list of those paths, valid until the entry is released. */
        ovx_primpath_list_t list{ OVX_INVALID_PRIMPATH_LIST };
    };

    /**
     * @brief Get a query over exactly these paths, in this order, building it on a miss.
     * @details The query and list are borrowed from the cache. They stay valid until s_kCapacity - 1 further misses
     * have evicted their entry (or until clear()), so a caller that holds one across further gets must make fewer than
     * s_kCapacity distinct gets meanwhile; one publication makes at most 6.
     * @param[in] stage Attached stage, the same one until clear().
     * @param[in] paths Prim paths of the stage's path dictionary.
     * @param[in] count Number of paths.
     * @return The query and its path list; both invalid when the dictionary or stage refuses them.
     */
    Query get(ovstage_instance_t* stage, const ovx_primpath_t* paths, size_t count)
    {
        ++m_clock;
        for (const auto& entry : m_entries)
        {
            if (entry->paths.size() == count && std::equal(paths, paths + count, entry->paths.begin()))
            {
                entry->lastUse = m_clock;
                return { entry->query.get(), entry->list.get() };
            }
        }
        auto* dictionary = ovstage_get_path_dictionary(stage);
        if (!dictionary)
        {
            return {};
        }
        auto entry = std::make_unique<Entry>(stage, dictionary);
        entry->paths.assign(paths, paths + count);
        entry->lastUse = m_clock;
        if (path_dictionary_create_path_list_from_paths(dictionary, paths, count, entry->list.getHandleSlot()).status !=
                OVX_API_SUCCESS ||
            entry->list.get() == OVX_INVALID_PRIMPATH_LIST ||
            ovstage_query_from_path_list(stage, entry->list.get(), entry->query.getHandleSlot()) != OVSTAGE_OK ||
            entry->query.get() == OVSTAGE_INVALID_QUERY_HANDLE)
        {
            return {};
        }
        if (m_entries.size() >= s_kCapacity)
        {
            const auto oldest =
                std::min_element(m_entries.begin(), m_entries.end(),
                                 [](const auto& left, const auto& right) { return left->lastUse < right->lastUse; });
            m_entries.erase(oldest);
        }
        m_entries.push_back(std::move(entry));
        return { m_entries.back()->query.get(), m_entries.back()->list.get() };
    }

    /**
     * @brief Get the attribute tokens of the stage's path dictionary, creating them once per dictionary.
     * @param[in] stage Attached stage.
     * @return The tokens, or nullptr when the dictionary refuses them.
     */
    const StageAttributeTokens* tokens(ovstage_instance_t* stage)
    {
        auto* dictionary = ovstage_get_path_dictionary(stage);
        if (!dictionary)
        {
            return nullptr;
        }
        if (dictionary != m_tokenDictionary)
        {
            const char* const names[] = { "omni:xform", "omni:fabric:worldMatrix", "worldMatrix" };
            ovx_string_t strings[3]{};
            for (size_t index = 0; index < 3; ++index)
            {
                strings[index] = { names[index], std::strlen(names[index]) };
            }
            ovx_token_t created[3]{ OVX_INVALID_TOKEN, OVX_INVALID_TOKEN, OVX_INVALID_TOKEN };
            if (path_dictionary_create_tokens_from_strings(dictionary, strings, 3, created).status != OVX_API_SUCCESS)
            {
                return nullptr;
            }
            m_tokens = { created[0], created[1], created[2] };
            m_tokenDictionary = dictionary;
        }
        return &m_tokens;
    }

    /**
     * @brief Release every cached query and forget the stage and its tokens.
     * @details Run it while the stage is still attached, before detaching it.
     */
    void clear() noexcept
    {
        m_entries.clear();
        m_tokenDictionary = nullptr;
    }

    /**
     * @brief Get the number of cached queries.
     * @return The number of entries.
     */
    size_t size() const noexcept
    {
        return m_entries.size();
    }

private:
    struct Entry
    {
        Entry(ovstage_instance_t* stage, path_dictionary_instance_t* dictionary) : list(dictionary), query(stage)
        {
        }

        std::vector<ovx_primpath_t> paths;
        uint64_t lastUse{ 0 };
        // The query is declared after its list, so it is released first.
        isaacsim::common::ovstage::PathListLease list;
        isaacsim::common::ovstage::QueryLease query;
    };

    std::vector<std::unique_ptr<Entry>> m_entries;
    uint64_t m_clock{ 0 };
    path_dictionary_instance_t* m_tokenDictionary{ nullptr };
    StageAttributeTokens m_tokens;
};

/**
 * @brief Per-step buffers of pose publication, kept across steps so a publication allocates only when it grows.
 * @details Each buffer belongs to one level of publication: the combined-output level, or the batch write that it
 * calls. A batch write may run twice per publication, one after the other, and reuses the same batch buffers.
 */
struct PoseScratch
{
    /** @brief Paths of the combined rigid-body and link outputs. */
    std::vector<ovx_primpath_t> combinedPaths;
    /** @brief Positions of the combined outputs. */
    std::vector<float> combinedPositions;
    /** @brief Orientations of the combined outputs. */
    std::vector<float> combinedOrientations;
    /** @brief Paths of a batch's rows. */
    std::vector<ovx_primpath_t> paths;
    /** @brief Rows of a batch that have not been reset. */
    std::vector<size_t> unresetRows;
    /** @brief Paths of the rows that read world matrices. */
    std::vector<ovx_primpath_t> worldPaths;
    /** @brief Per-axis scales of a batch's rows. */
    std::vector<double> scales;
    /** @brief Per-axis scales of the rows that read world matrices. */
    std::vector<double> worldScales;
    /** @brief World matrices of a batch's rows; driven kinematic rows hold local matrices while they are written. */
    std::vector<double> matrices;
    /** @brief World matrices of the driven kinematic rows, restored after the write. */
    std::vector<double> drivenWorlds;
    /** @brief Dynamic-row mask. */
    std::vector<uint64_t> dynamicMask;
    /** @brief Kinematic-row mask. */
    std::vector<uint64_t> kinematicMask;
    /** @brief Mask of the rows whose local transforms are written. */
    std::vector<uint64_t> localMask;
    /** @brief Paths of the driven kinematic rows. */
    std::vector<ovx_primpath_t> drivenPaths;
    /** @brief Driven kinematic rows. */
    std::vector<size_t> drivenRows;
    /** @brief Stack-reset values. */
    std::vector<uint8_t> resets;
};

/**
 * @brief What pose publication and kinematic input keep across the steps of one attachment.
 */
struct PublicationCache
{
    /** @brief Stage queries and tokens. */
    StageQueryCache queries;
    /** @brief Publication buffers. */
    PoseScratch scratch;
};

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
