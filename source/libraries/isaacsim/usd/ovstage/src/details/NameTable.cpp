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

#include "NameTable.hpp"

#include "WorldStateNative.hpp"

#include <isaacsim/common/interfaces/Types.hpp>

#include <cstddef>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace isaacsim::usd::ovstage::details
{

std::vector<ovx_primpath_t> NameTable::paths(path_dictionary_instance_t* dictionary, const std::vector<std::string>& paths)
{
    std::vector<ovx_primpath_t> ids(paths.size(), OVX_INVALID_PRIMPATH);
    std::lock_guard<std::mutex> lock(m_mutex);
    _bind(dictionary);
    // Each distinct unknown path is interned once, however often the list repeats it.
    std::unordered_map<std::string_view, size_t> unknown;
    std::vector<ovx_string_t> strings;
    std::vector<size_t> slots(paths.size(), 0);
    for (size_t row = 0; row < paths.size(); ++row)
    {
        if (const auto found = m_pathIds.find(paths[row]); found != m_pathIds.end())
        {
            ids[row] = found->second;
            continue;
        }
        const auto [entry, added] = unknown.emplace(paths[row], strings.size());
        if (added)
        {
            strings.push_back({ paths[row].data(), paths[row].size() });
        }
        slots[row] = entry->second;
    }
    if (strings.empty())
    {
        return ids;
    }
    std::vector<ovx_primpath_t> interned(strings.size(), OVX_INVALID_PRIMPATH);
    checkDictionary(dictionary, path_dictionary_create_paths_from_strings(
                                    dictionary, strings.data(), strings.size(), interned.data()));
    _makeRoom(m_pathIds, strings.size());
    for (size_t index = 0; index < strings.size(); ++index)
    {
        m_pathIds.emplace(std::string(strings[index].ptr, strings[index].length), interned[index]);
    }
    for (size_t row = 0; row < paths.size(); ++row)
    {
        if (ids[row] == OVX_INVALID_PRIMPATH)
        {
            ids[row] = interned[slots[row]];
        }
    }
    return ids;
}

std::string NameTable::path(path_dictionary_instance_t* dictionary, ovx_primpath_t id)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    _bind(dictionary);
    if (const auto found = m_pathStrings.find(id); found != m_pathStrings.end())
    {
        return found->second;
    }
    auto text = resolvePath(dictionary, id);
    _makeRoom(m_pathStrings, 1);
    m_pathStrings.emplace(id, text);
    return text;
}

ovx_token_t NameTable::token(path_dictionary_instance_t* dictionary, std::string_view name)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    _bind(dictionary);
    if (const auto found = m_tokens.find(name); found != m_tokens.end())
    {
        return found->second;
    }
    const ovx_string_t text{ name.data(), name.size() };
    ovx_token_t token = OVX_INVALID_TOKEN;
    checkDictionary(dictionary, path_dictionary_create_tokens_from_strings(dictionary, &text, 1, &token));
    _makeRoom(m_tokens, 1);
    m_tokens.emplace(std::string(name), token);
    return token;
}

size_t NameTable::size() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_pathIds.size() + m_pathStrings.size() + m_tokens.size();
}

void NameTable::_bind(path_dictionary_instance_t* dictionary)
{
    if (!m_dictionary)
    {
        m_dictionary = dictionary;
    }
    else if (dictionary != m_dictionary)
    {
        throw interfaces::Status{ interfaces::StatusCode::eInternalError,
                                  "A world-state name table serves the dictionary of one stage only",
                                  {} };
    }
}

} // namespace isaacsim::usd::ovstage::details
