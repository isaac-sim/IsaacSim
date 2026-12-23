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

#include <isaacsim/context/local/details/PublishSet.hpp>

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

namespace
{

/** @brief The paths in first-listed order, each once, in time linear in their count, as hits read thousands. */
std::vector<std::string> deduplicate(const std::vector<std::string>& paths)
{
    std::vector<std::string> unique;
    unique.reserve(paths.size());
    std::unordered_set<std::string_view> seen;
    seen.reserve(paths.size());
    for (const auto& path : paths)
    {
        if (seen.insert(path).second)
        {
            unique.push_back(path);
        }
    }
    return unique;
}

} // namespace

PublishSet::PublishSet(uint64_t expiry, size_t pairLimit) : m_expiry(expiry), m_pairLimit(pairLimit)
{
}

void PublishSet::_addPairs(const EntryKey& key)
{
    auto& pairs = m_pairs[std::get<1>(key)];
    for (const auto& path : std::get<2>(key))
    {
        if (pairs[path].references++ == 0)
        {
            ++m_pairCount;
        }
    }
}

void PublishSet::_erase(std::map<EntryKey, Entry>::iterator entry)
{
    const auto& [owner, field, paths, declared] = entry->first;
    const auto pairs = m_pairs.find(field);
    for (const auto& path : paths)
    {
        const auto pair = pairs->second.find(path);
        if (--pair->second.references == 0)
        {
            pairs->second.erase(pair);
            --m_pairCount;
        }
    }
    if (pairs->second.empty())
    {
        m_pairs.erase(pairs);
    }
    if (!declared)
    {
        m_order.erase(entry->second.order);
    }
    m_entries.erase(entry);
}

void PublishSet::_evictOverLimit()
{
    while (m_pairCount > m_pairLimit && !m_order.empty())
    {
        _erase(m_entries.find(*m_order.front()));
    }
}

void PublishSet::declare(const void* owner, const std::vector<std::string>& paths, const std::string& field)
{
    if (paths.empty())
    {
        return;
    }
    std::lock_guard lock(m_mutex);
    const auto [entry, added] = m_entries.try_emplace(EntryKey{ owner, field, deduplicate(paths), true });
    if (added)
    {
        _addPairs(entry->first);
        _evictOverLimit();
    }
}

void PublishSet::release(const void* owner)
{
    std::lock_guard lock(m_mutex);
    for (auto entry = m_entries.begin(); entry != m_entries.end();)
    {
        const auto next = std::next(entry);
        if (std::get<0>(entry->first) == owner)
        {
            _erase(entry);
        }
        entry = next;
    }
}

bool PublishSet::joinMiss(const void* owner, const std::vector<std::string>& paths, const std::string& field)
{
    std::lock_guard lock(m_mutex);
    ++m_statistics.misses;
    if (!m_attachment || paths.empty())
    {
        return false;
    }
    EntryKey key{ owner, field, deduplicate(paths), false };
    const auto [entry, added] = m_entries.try_emplace(key);
    entry->second.touched = m_publications;
    if (added)
    {
        entry->second.order = m_order.insert(m_order.end(), &entry->first);
        _addPairs(entry->first);
        _evictOverLimit();
        return m_entries.count(key) != 0;
    }
    m_order.splice(m_order.end(), m_order, entry->second.order);
    return true;
}

void PublishSet::touch(const void* owner, const std::vector<std::string>& paths, const std::string& field)
{
    std::lock_guard lock(m_mutex);
    ++m_statistics.hits;
    const auto entry = m_entries.find(EntryKey{ owner, field, deduplicate(paths), false });
    if (entry != m_entries.end())
    {
        entry->second.touched = m_publications;
        m_order.splice(m_order.end(), m_order, entry->second.order);
    }
}

bool PublishSet::empty() const
{
    std::lock_guard lock(m_mutex);
    return m_pairs.empty();
}

std::vector<PublishSet::Group> PublishSet::snapshot() const
{
    std::map<std::vector<std::string>, std::vector<std::string>> fieldsByPaths;
    {
        std::lock_guard lock(m_mutex);
        for (const auto& [field, pairs] : m_pairs)
        {
            std::vector<std::string> paths;
            paths.reserve(pairs.size());
            for (const auto& [path, pair] : pairs)
            {
                paths.push_back(path);
            }
            fieldsByPaths[std::move(paths)].push_back(field);
        }
    }
    std::vector<Group> groups;
    groups.reserve(fieldsByPaths.size());
    for (auto& [paths, fields] : fieldsByPaths)
    {
        groups.push_back({ paths, std::move(fields) });
    }
    return groups;
}

void PublishSet::attach(uint64_t attachment)
{
    std::lock_guard lock(m_mutex);
    m_attachment = attachment;
}

void PublishSet::detach(uint64_t attachment)
{
    std::lock_guard lock(m_mutex);
    if (m_attachment != attachment)
    {
        return;
    }
    while (!m_order.empty())
    {
        _erase(m_entries.find(*m_order.front()));
    }
    for (auto& [field, pairs] : m_pairs)
    {
        for (auto& [path, pair] : pairs)
        {
            pair.stamp.reset();
        }
    }
    m_attachment.reset();
}

void PublishSet::published(
    uint64_t attachment, const std::vector<Group>& written, uint64_t generation, uint64_t ordinal, int64_t time)
{
    std::lock_guard lock(m_mutex);
    if (m_attachment != attachment)
    {
        return;
    }
    for (const auto& group : written)
    {
        for (const auto& field : group.fields)
        {
            const auto pairs = m_pairs.find(field);
            if (pairs == m_pairs.end())
            {
                continue;
            }
            for (const auto& path : group.paths)
            {
                const auto pair = pairs->second.find(path);
                if (pair != pairs->second.end())
                {
                    pair->second.stamp = Stamp{ attachment, generation, ordinal, time };
                }
            }
        }
    }
    ++m_publications;
    // Touches only move entries to the back, so the expired entries are the front of the order.
    while (!m_order.empty())
    {
        const auto entry = m_entries.find(*m_order.front());
        if (m_publications - entry->second.touched < m_expiry)
        {
            break;
        }
        _erase(entry);
    }
}

bool PublishSet::isStamped(const std::string& field, const std::vector<std::string>& paths, uint64_t generation) const
{
    std::lock_guard lock(m_mutex);
    return _stamped(field, paths, generation, nullptr, nullptr);
}

bool PublishSet::isFresh(const std::string& field,
                         const std::vector<std::string>& paths,
                         uint64_t generation,
                         const std::vector<uint64_t>& rowOrdinals,
                         int64_t* time) const
{
    std::lock_guard lock(m_mutex);
    return paths.size() == rowOrdinals.size() && _stamped(field, paths, generation, &rowOrdinals, time);
}

bool PublishSet::_stamped(const std::string& field,
                          const std::vector<std::string>& paths,
                          uint64_t generation,
                          const std::vector<uint64_t>* rowOrdinals,
                          int64_t* time) const
{
    if (!m_hitsEnabled || !m_attachment || paths.empty())
    {
        return false;
    }
    const auto pairs = m_pairs.find(field);
    if (pairs == m_pairs.end())
    {
        return false;
    }
    for (size_t row = 0; row < paths.size(); ++row)
    {
        const auto pair = pairs->second.find(paths[row]);
        if (pair == pairs->second.end() || !pair->second.stamp)
        {
            return false;
        }
        const auto& stamp = *pair->second.stamp;
        if (stamp.attachment != *m_attachment || stamp.generation != generation ||
            (rowOrdinals && stamp.ordinal != (*rowOrdinals)[row]))
        {
            return false;
        }
        // One generation is one publication's, so every row has its time.
        if (time)
        {
            *time = stamp.time;
        }
    }
    return true;
}

PublishSet::Statistics PublishSet::statistics() const
{
    std::lock_guard lock(m_mutex);
    return m_statistics;
}

void PublishSet::setHitsEnabled(bool enabled)
{
    std::lock_guard lock(m_mutex);
    m_hitsEnabled = enabled;
}

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
