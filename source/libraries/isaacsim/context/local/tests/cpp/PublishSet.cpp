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

// The publish set against a brute-force model that recomputes every pair from the live entries after each operation.

#include <doctest/doctest.h>
#include <isaacsim/context/local/details/PublishSet.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace
{

using isaacsim::context::local::details::PublishSet;
using FieldPath = std::pair<std::string, std::string>;

std::vector<std::string> deduplicate(const std::vector<std::string>& paths)
{
    std::vector<std::string> unique;
    for (const auto& path : paths)
    {
        if (std::find(unique.begin(), unique.end(), path) == unique.end())
        {
            unique.push_back(path);
        }
    }
    return unique;
}

/** @brief The publish set's rules, applied by scanning every entry, with no reference counts or touch order. */
class Model
{
public:
    Model(uint64_t expiry, size_t limit) : m_expiry(expiry), m_limit(limit)
    {
    }

    void declare(const void* owner, const std::vector<std::string>& paths, const std::string& field)
    {
        if (paths.empty())
        {
            return;
        }
        if (!_find(owner, field, deduplicate(paths), true))
        {
            m_entries.push_back({ owner, field, deduplicate(paths), true, m_publications, ++m_sequence });
        }
        _settle();
    }

    void release(const void* owner)
    {
        m_entries.erase(std::remove_if(m_entries.begin(), m_entries.end(),
                                       [owner](const Entry& entry) { return entry.owner == owner; }),
                        m_entries.end());
        _settle();
    }

    bool joinMiss(const void* owner, const std::vector<std::string>& paths, const std::string& field)
    {
        ++m_statistics.misses;
        if (!m_attachment || paths.empty())
        {
            return false;
        }
        if (auto* entry = _find(owner, field, deduplicate(paths), false))
        {
            entry->touched = m_publications;
            entry->sequence = ++m_sequence;
        }
        else
        {
            m_entries.push_back({ owner, field, deduplicate(paths), false, m_publications, ++m_sequence });
        }
        _settle();
        return _find(owner, field, deduplicate(paths), false) != nullptr;
    }

    void touch(const void* owner, const std::vector<std::string>& paths, const std::string& field)
    {
        ++m_statistics.hits;
        if (auto* entry = _find(owner, field, deduplicate(paths), false))
        {
            entry->touched = m_publications;
            entry->sequence = ++m_sequence;
        }
    }

    std::vector<PublishSet::Group> snapshot() const
    {
        std::map<std::string, std::vector<std::string>> byField;
        for (const auto& [field, path] : _covered())
        {
            byField[field].push_back(path);
        }
        std::map<std::vector<std::string>, std::vector<std::string>> byPaths;
        for (const auto& [field, paths] : byField)
        {
            byPaths[paths].push_back(field);
        }
        std::vector<PublishSet::Group> groups;
        for (const auto& [paths, fields] : byPaths)
        {
            groups.push_back({ paths, fields });
        }
        return groups;
    }

    void attach(uint64_t attachment)
    {
        m_attachment = attachment;
    }

    std::optional<uint64_t> getAttachment() const
    {
        return m_attachment;
    }

    void detach(uint64_t attachment)
    {
        if (m_attachment != attachment)
        {
            return;
        }
        m_entries.erase(
            std::remove_if(m_entries.begin(), m_entries.end(), [](const Entry& entry) { return !entry.declared; }),
            m_entries.end());
        m_stamps.clear();
        m_attachment.reset();
        _settle();
    }

    void published(uint64_t attachment,
                   const std::vector<PublishSet::Group>& written,
                   uint64_t generation,
                   uint64_t ordinal,
                   int64_t time)
    {
        if (m_attachment != attachment)
        {
            return;
        }
        const auto pairs = _covered();
        for (const auto& group : written)
        {
            for (const auto& field : group.fields)
            {
                for (const auto& path : group.paths)
                {
                    if (pairs.count({ field, path }))
                    {
                        m_stamps[{ field, path }] = { attachment, generation, ordinal, time };
                    }
                }
            }
        }
        ++m_publications;
        m_entries.erase(std::remove_if(m_entries.begin(), m_entries.end(),
                                       [this](const Entry& entry)
                                       { return !entry.declared && m_publications - entry.touched >= m_expiry; }),
                        m_entries.end());
        _settle();
    }

    bool isFresh(const std::string& field,
                 const std::vector<std::string>& paths,
                 uint64_t generation,
                 const std::vector<uint64_t>& rowOrdinals,
                 int64_t* time) const
    {
        if (!m_attachment || paths.empty() || paths.size() != rowOrdinals.size())
        {
            return false;
        }
        for (size_t row = 0; row < paths.size(); ++row)
        {
            const auto stamp = m_stamps.find({ field, paths[row] });
            if (stamp == m_stamps.end() || stamp->second.attachment != *m_attachment ||
                stamp->second.generation != generation || stamp->second.ordinal != rowOrdinals[row])
            {
                return false;
            }
            *time = stamp->second.time;
        }
        return true;
    }

    bool isStamped(const std::string& field, const std::vector<std::string>& paths, uint64_t generation) const
    {
        return m_attachment && !paths.empty() &&
               std::all_of(paths.begin(), paths.end(),
                           [&](const auto& path)
                           {
                               const auto stamp = m_stamps.find({ field, path });
                               return stamp != m_stamps.end() && stamp->second.attachment == *m_attachment &&
                                      stamp->second.generation == generation;
                           });
    }

    PublishSet::Statistics statistics() const
    {
        return m_statistics;
    }

private:
    struct Entry
    {
        const void* owner;
        std::string field;
        std::vector<std::string> paths;
        bool declared;
        uint64_t touched;
        uint64_t sequence;
    };
    struct Stamp
    {
        uint64_t attachment;
        uint64_t generation;
        uint64_t ordinal;
        int64_t time;
    };

    Entry* _find(const void* owner, const std::string& field, const std::vector<std::string>& paths, bool declared)
    {
        for (auto& entry : m_entries)
        {
            if (entry.owner == owner && entry.field == field && entry.paths == paths && entry.declared == declared)
            {
                return &entry;
            }
        }
        return nullptr;
    }

    std::set<FieldPath> _covered() const
    {
        std::set<FieldPath> pairs;
        for (const auto& entry : m_entries)
        {
            for (const auto& path : entry.paths)
            {
                pairs.insert({ entry.field, path });
            }
        }
        return pairs;
    }

    /** @brief Drops anonymous entries, least recently touched first, while over the bound, then orphaned stamps. */
    void _settle()
    {
        while (_covered().size() > m_limit)
        {
            auto oldest = m_entries.end();
            for (auto entry = m_entries.begin(); entry != m_entries.end(); ++entry)
            {
                if (!entry->declared && (oldest == m_entries.end() || entry->sequence < oldest->sequence))
                {
                    oldest = entry;
                }
            }
            if (oldest == m_entries.end())
            {
                break;
            }
            m_entries.erase(oldest);
        }
        const auto pairs = _covered();
        for (auto stamp = m_stamps.begin(); stamp != m_stamps.end();)
        {
            stamp = pairs.count(stamp->first) ? std::next(stamp) : m_stamps.erase(stamp);
        }
    }

    const uint64_t m_expiry;
    const size_t m_limit;
    std::vector<Entry> m_entries;
    std::map<FieldPath, Stamp> m_stamps;
    uint64_t m_publications = 0;
    uint64_t m_sequence = 0;
    PublishSet::Statistics m_statistics;
    std::optional<uint64_t> m_attachment;
};

bool sameGroups(const std::vector<PublishSet::Group>& left, const std::vector<PublishSet::Group>& right)
{
    return std::equal(left.begin(), left.end(), right.begin(), right.end(),
                      [](const PublishSet::Group& a, const PublishSet::Group& b)
                      { return a.paths == b.paths && a.fields == b.fields; });
}

/**
 * @brief Runs random operations on the set and the model, with a simulated store that holds the ordinal of each
 * pair's latest row, and compares the snapshot and freshness probes after each one.
 */
void runModel(uint32_t seed, uint64_t expiry, size_t limit, size_t operations)
{
    std::mt19937 random(seed);
    const auto pick = [&](size_t count) { return std::uniform_int_distribution<size_t>(0, count - 1)(random); };
    const std::vector<std::string> fields{ "physics:velocity", "physics:angularVelocity", "articulation:dof-positions" };
    const std::vector<std::string> prims{ "/A", "/B", "/C", "/D", "/E", "/F", "/G", "/H" };
    const int owners[3] = {};
    const auto owner = [&] { return static_cast<const void*>(&owners[pick(3)]); };
    // A selection with repeats, of one to four prims, or sometimes none.
    const auto selection = [&]
    {
        std::vector<std::string> paths(pick(8) == 0 ? 0 : 1 + pick(4));
        for (auto& path : paths)
        {
            path = prims[pick(prims.size())];
        }
        return paths;
    };

    PublishSet set(expiry, limit);
    Model model(expiry, limit);
    std::map<FieldPath, uint64_t> store;
    uint64_t generation = 1;
    uint64_t ordinal = 10;
    uint64_t attachments = 0;
    size_t freshProbes = 0;
    for (size_t step = 0; step < operations; ++step)
    {
        CAPTURE(seed);
        CAPTURE(step);
        const auto operation = pick(13);
        if (operation <= 1)
        {
            const auto who = owner();
            const auto paths = selection();
            const auto& field = fields[pick(fields.size())];
            set.declare(who, paths, field);
            model.declare(who, paths, field);
        }
        else if (operation == 2)
        {
            const auto who = owner();
            set.release(who);
            model.release(who);
        }
        else if (operation <= 4)
        {
            const auto who = owner();
            const auto paths = selection();
            const auto& field = fields[pick(fields.size())];
            REQUIRE_EQ(set.joinMiss(who, paths, field), model.joinMiss(who, paths, field));
        }
        else if (operation == 5)
        {
            const auto who = owner();
            const auto paths = selection();
            const auto& field = fields[pick(fields.size())];
            set.touch(who, paths, field);
            model.touch(who, paths, field);
        }
        else if (operation <= 8)
        {
            // A publication of the snapshot: whole, partial, or failed, with a read joining between the snapshot and
            // the record, which the publication did not write.
            auto groups = set.snapshot();
            REQUIRE_UNARY(sameGroups(groups, model.snapshot()));
            const auto sampled = generation;
            ++ordinal;
            if (pick(4) == 0)
            {
                const auto who = owner();
                const auto paths = selection();
                const auto& field = fields[pick(fields.size())];
                REQUIRE_EQ(set.joinMiss(who, paths, field), model.joinMiss(who, paths, field));
            }
            const auto variant = pick(4);
            if (variant == 0)
            {
                continue;
            }
            std::vector<PublishSet::Group> written;
            for (const auto& group : groups)
            {
                for (const auto& field : group.fields)
                {
                    for (const auto& path : group.paths)
                    {
                        if (variant == 1 && pick(2) == 0)
                        {
                            continue;
                        }
                        written.push_back({ { path }, { field } });
                        store[{ field, path }] = ordinal;
                    }
                }
            }
            const auto attachment = model.getAttachment().value_or(0) + (pick(8) == 0 ? 1 : 0);
            // Each publication holds its own engine data time.
            const auto time = static_cast<int64_t>(ordinal) * 1'000;
            set.published(attachment, written, sampled, ordinal, time);
            model.published(attachment, written, sampled, ordinal, time);
        }
        else if (operation == 9)
        {
            ++generation;
        }
        else if (operation == 10)
        {
            // Another writer replaces a row, as a participant, a view or an input written before attach does.
            store[{ fields[pick(fields.size())], prims[pick(prims.size())] }] = ++ordinal;
        }
        else if (operation == 11)
        {
            set.attach(++attachments);
            model.attach(attachments);
        }
        else
        {
            const auto attachment = pick(3) == 0 ? attachments + 1 : attachments;
            set.detach(attachment);
            model.detach(attachment);
        }
        REQUIRE_UNARY(sameGroups(set.snapshot(), model.snapshot()));
        REQUIRE_EQ(set.empty(), model.snapshot().empty());
        for (size_t probe = 0; probe < 4; ++probe)
        {
            const auto& field = fields[pick(fields.size())];
            const auto paths = selection();
            std::vector<uint64_t> rows;
            for (const auto& path : paths)
            {
                const auto found = store.find({ field, path });
                rows.push_back(found == store.end() ? 0 : found->second);
            }
            const auto now = pick(6) == 0 ? generation - 1 : generation;
            if (!rows.empty() && pick(6) == 0)
            {
                rows[pick(rows.size())] += 1;
            }
            int64_t time = -1;
            int64_t modelTime = -1;
            const bool fresh = set.isFresh(field, paths, now, rows, &time);
            REQUIRE_EQ(fresh, model.isFresh(field, paths, now, rows, &modelTime));
            const bool stamped = set.isStamped(field, paths, now);
            REQUIRE_EQ(stamped, model.isStamped(field, paths, now));
            REQUIRE_UNARY(!fresh || stamped);
            if (fresh)
            {
                REQUIRE_EQ(time, modelTime);
            }
            freshProbes += fresh ? 1 : 0;
        }
        REQUIRE_EQ(set.statistics().hits, model.statistics().hits);
        REQUIRE_EQ(set.statistics().misses, model.statistics().misses);
    }
    // The sequence reached fresh selections, so the probes compared more than misses.
    CHECK_GT(freshProbes, operations / 50);
}

} // namespace

TEST_SUITE("context local publish set")
{
    TEST_CASE("the set matches a brute-force model over random operations")
    {
        for (const uint32_t seed : { 1u, 7u, 42u, 1234u })
        {
            // A small bound and expiry, so eviction and expiry happen often.
            runModel(seed, 5, 12, 10'000);
        }
        // A bound no sequence reaches, so only expiry drops anonymous entries.
        runModel(99, 9, 1'000, 10'000);
    }

    TEST_CASE("an anonymous entry expires after 600 publications without a touch, and a declared one stays")
    {
        PublishSet set;
        const int reader = 0;
        const int declarer = 0;
        set.attach(1);
        set.declare(&declarer, { "/Declared" }, "physics:velocity");
        REQUIRE(set.joinMiss(&reader, { "/Hot" }, "physics:velocity"));
        REQUIRE(set.joinMiss(&reader, { "/Cold" }, "physics:velocity"));
        const auto paths = [&]
        {
            const auto groups = set.snapshot();
            return groups.empty() ? std::vector<std::string>{} : groups.front().paths;
        };
        for (uint64_t publication = 1; publication < PublishSet::s_kExpiry; ++publication)
        {
            set.published(1, set.snapshot(), 1, publication, 0);
            set.touch(&reader, { "/Hot" }, "physics:velocity");
        }
        CHECK_EQ(paths(), std::vector<std::string>{ "/Cold", "/Declared", "/Hot" });
        set.published(1, set.snapshot(), 1, PublishSet::s_kExpiry, 0);
        CHECK_EQ(paths(), std::vector<std::string>{ "/Declared", "/Hot" });
        // Detach drops anonymous entries and stamps; release drops declared ones.
        CHECK_UNARY(set.isFresh("physics:velocity", { "/Declared" }, 1, { PublishSet::s_kExpiry }));
        set.detach(1);
        CHECK_EQ(paths(), std::vector<std::string>{ "/Declared" });
        CHECK_FALSE(set.isFresh("physics:velocity", { "/Declared" }, 1, { PublishSet::s_kExpiry }));
        CHECK_FALSE(set.joinMiss(&reader, { "/Hot" }, "physics:velocity"));
        set.release(&declarer);
        CHECK_UNARY(set.snapshot().empty());
    }

    TEST_CASE("the set holds at most 65,536 pairs and drops the least recently touched anonymous entries")
    {
        PublishSet set;
        const int reader = 0;
        set.attach(1);
        const auto selection = [](size_t first)
        {
            std::vector<std::string> paths;
            for (size_t index = first; index < first + 4'096; ++index)
            {
                paths.push_back("/Body" + std::to_string(index));
            }
            return paths;
        };
        for (size_t entry = 0; entry < PublishSet::s_kPairLimit / 4'096; ++entry)
        {
            REQUIRE(set.joinMiss(&reader, selection(entry * 4'096), "physics:velocity"));
        }
        set.touch(&reader, selection(0), "physics:velocity");
        // One more entry drops the oldest touch: the second, not the first, which was touched since.
        REQUIRE(set.joinMiss(&reader, selection(PublishSet::s_kPairLimit), "physics:velocity"));
        const auto groups = set.snapshot();
        REQUIRE_EQ(groups.size(), 1);
        CHECK_EQ(groups.front().paths.size(), PublishSet::s_kPairLimit);
        CHECK(std::binary_search(groups.front().paths.begin(), groups.front().paths.end(), std::string("/Body0")));
        CHECK_FALSE(
            std::binary_search(groups.front().paths.begin(), groups.front().paths.end(), std::string("/Body4096")));
    }
}
