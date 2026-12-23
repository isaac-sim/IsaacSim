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

#include <cstddef>
#include <iterator>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

/**
 * @class SelectionCache
 * @brief The values made for the most recently used ordered lists of prim paths, such as the native queries that
 * select them, bounded by entries, paths and path bytes.
 * @details A list is matched exactly, order included. A list that exceeds the path or byte bound alone is not kept.
 * The values an insertion evicts, and every value on close(), are handed to the caller, so that none is destroyed under
 * the cache's lock; a value a caller holds outlives its eviction. After close(), nothing is kept. Thread-safe.
 * @tparam Value Type of the values.
 */
template <typename Value>
class SelectionCache
{
public:
    /** @brief A kept value. */
    using Entry = std::shared_ptr<const Value>;

    /**
     * @brief Create an empty cache.
     * @param[in] maximumEntries Most lists kept.
     * @param[in] maximumPaths Most paths of all kept lists together.
     * @param[in] maximumBytes Most bytes of all kept paths together.
     */
    SelectionCache(size_t maximumEntries, size_t maximumPaths, size_t maximumBytes)
        : m_maximumEntries(maximumEntries), m_maximumPaths(maximumPaths), m_maximumBytes(maximumBytes)
    {
    }

    SelectionCache(const SelectionCache&) = delete;
    SelectionCache& operator=(const SelectionCache&) = delete;

    /**
     * @brief Get the value kept for a list, which becomes the most recently used.
     * @param[in] paths Prim paths, in order.
     * @return The value, or nullptr if none is kept for @p paths.
     */
    Entry find(const std::vector<std::string>& paths)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        for (auto item = m_items.begin(); item != m_items.end(); ++item)
        {
            if (item->paths == paths)
            {
                m_items.splice(m_items.begin(), m_items, item);
                return m_items.front().value;
            }
        }
        return nullptr;
    }

    /**
     * @brief Keep a value for a list as the most recently used, evicting the least recently used lists past a bound.
     * @details Nothing is kept for a list already kept, a list past a bound alone, or after close().
     * @param[in] paths Prim paths, in order.
     * @param[in] value Value made for @p paths.
     * @return The evicted values, for the caller to release outside every lock it can.
     */
    std::vector<Entry> insert(const std::vector<std::string>& paths, Entry value)
    {
        size_t bytes = 0;
        for (const auto& path : paths)
        {
            bytes += path.size();
        }
        std::vector<Entry> evicted;
        if (paths.size() > m_maximumPaths || bytes > m_maximumBytes || m_maximumEntries == 0)
        {
            return evicted;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_closed)
        {
            return evicted;
        }
        for (const auto& item : m_items)
        {
            if (item.paths == paths)
            {
                return evicted;
            }
        }
        while (!m_items.empty() && (m_items.size() >= m_maximumEntries || m_paths + paths.size() > m_maximumPaths ||
                                    m_bytes + bytes > m_maximumBytes))
        {
            auto& oldest = m_items.back();
            m_paths -= oldest.paths.size();
            m_bytes -= oldest.bytes;
            evicted.push_back(std::move(oldest.value));
            m_items.pop_back();
        }
        m_items.push_front(Item{ paths, bytes, std::move(value) });
        m_paths += paths.size();
        m_bytes += bytes;
        return evicted;
    }

    /**
     * @brief Stop keeping values, now and after.
     * @return Every kept value, for the caller to release.
     */
    std::vector<Entry> close()
    {
        std::vector<Entry> released;
        std::lock_guard<std::mutex> lock(m_mutex);
        m_closed = true;
        for (auto& item : m_items)
        {
            released.push_back(std::move(item.value));
        }
        m_items.clear();
        m_paths = 0;
        m_bytes = 0;
        return released;
    }

private:
    struct Item
    {
        std::vector<std::string> paths;
        size_t bytes;
        Entry value;
    };

    const size_t m_maximumEntries;
    const size_t m_maximumPaths;
    const size_t m_maximumBytes;
    std::mutex m_mutex;
    // Most recently used first.
    std::list<Item> m_items;
    size_t m_paths = 0;
    size_t m_bytes = 0;
    bool m_closed = false;
};

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
