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

#include <ovx/path_dictionary/path_dictionary.h>

#include <cstddef>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace isaacsim::usd::ovstage::details
{

/**
 * @class NameTable
 * @brief The native ids of the prim paths and attribute names that a stage's world-state access has used.
 * @details A path dictionary parses a path string each time it interns one. Steps of a run name the same prims and
 * attributes again and again, so the stage keeps the ids it learned and interns only names it has not seen. Ids
 * never change while the dictionary lives: a removed prim keeps its path id, and the same string returns the same
 * id. Every world-state access object of a stage shares its table; the table lives as long as the stage.
 *
 * The table serves one dictionary: the first call binds it, and a call with another dictionary fails. It keeps path
 * ids, path strings and attribute tokens apart, each up to a limit; past it, that kind is forgotten and learned again,
 * which bounds memory on a stage whose names keep changing without letting reads evict the ids writes use. Every member
 * function is safe to call from several threads at once.
 */
class NameTable
{
public:
    /** @brief Default limit on the names of each kind the table holds, about 30 MB of path strings per kind. */
    static constexpr size_t s_kDefaultLimit = size_t{ 1 } << 18;

    /**
     * @brief Create an empty table.
     * @param[in] limit Number of names of each kind the table holds before it forgets that kind.
     */
    explicit NameTable(size_t limit = s_kDefaultLimit) : m_limit(limit)
    {
    }

    NameTable(const NameTable&) = delete;
    NameTable& operator=(const NameTable&) = delete;

    /**
     * @brief Get the native ids of prim paths, interning those not seen before with one dictionary call.
     * @param[in] dictionary Path dictionary of the stage the table serves.
     * @param[in] paths Prim path strings.
     * @return The ids, in the order of @p paths.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary rejects a path, in which case
     *         the table learns none of them, or if @p dictionary is not the one the table serves.
     */
    std::vector<ovx_primpath_t> paths(path_dictionary_instance_t* dictionary, const std::vector<std::string>& paths);

    /**
     * @brief Get the path string of a native prim path id.
     * @param[in] dictionary Path dictionary of the stage the table serves.
     * @param[in] id Prim path id.
     * @return The absolute path.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary cannot resolve @p id, or if
     *         @p dictionary is not the one the table serves.
     */
    std::string path(path_dictionary_instance_t* dictionary, ovx_primpath_t id);

    /**
     * @brief Get the native token of an attribute name, interning it if not seen before.
     * @param[in] dictionary Path dictionary of the stage the table serves.
     * @param[in] name Attribute name.
     * @return The token.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the dictionary rejects @p name, or if
     *         @p dictionary is not the one the table serves.
     */
    ovx_token_t token(path_dictionary_instance_t* dictionary, std::string_view name);

    /**
     * @brief Get the number of names the table holds.
     * @return Path strings, path ids and attribute names held.
     */
    size_t size() const;

private:
    /**
     * @brief Bind the table to its dictionary on first use, and refuse any other; the caller holds m_mutex.
     * @param[in] dictionary Dictionary of the call.
     * @throws isaacsim::common::interfaces::Status With eInternalError if the table serves another dictionary.
     */
    void _bind(path_dictionary_instance_t* dictionary);

    /**
     * @brief Forget the names of one kind if adding more would pass the limit; the caller holds m_mutex.
     * @param[in,out] names The names of one kind.
     * @param[in] incoming Number of names about to be added.
     */
    template <typename Names>
    void _makeRoom(Names& names, size_t incoming) const
    {
        if (names.size() + incoming > m_limit)
        {
            names.clear();
        }
    }

    const size_t m_limit;
    path_dictionary_instance_t* m_dictionary = nullptr;
    mutable std::mutex m_mutex;
    std::unordered_map<std::string, ovx_primpath_t> m_pathIds;
    std::unordered_map<ovx_primpath_t, std::string> m_pathStrings;
    std::map<std::string, ovx_token_t, std::less<>> m_tokens;
};

} // namespace isaacsim::usd::ovstage::details
