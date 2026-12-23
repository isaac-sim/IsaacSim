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

#include <isaacsim/context/local/Export.h>

#include <cstddef>
#include <cstdint>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
/// @cond INTERNAL
namespace details
{

/**
 * @brief The (physics output name, prim) pairs whose engine state physics publishes into a stage at each output, with
 * the stamp of each pair's last publication.
 * @details A pair is in the set while an entry lists it, and loses its stamp when it leaves. A declared entry stays
 * until its owner's release(). An anonymous entry (joinMiss()), one per owner, name and selection, also leaves at
 * detach(), after s_kExpiry publications without a touch, and, least recently touched first, while the set holds more
 * than s_kPairLimit pairs. A stamp is (attachment, engine generation sampled before the engine read, ordinal written,
 * engine data time). Every member may be called from any thread; the mutex is held only for the call.
 *
 * The pair limit bounds pairs, not entries: anonymous entries of many distinct selections of the same prims each keep
 * their own list of prims until they expire. Expiry counts successful publications only, so while no publication
 * stores a row, as while every engine read of the set fails, no entry expires and each output reads the set again.
 */
class ISAACSIM_CONTEXT_LOCAL_API PublishSet
{
public:
    /** @brief Names that share one list of prims, which one engine read serves. */
    struct Group
    {
        /** @brief Prims, sorted, each once. */
        std::vector<std::string> paths;
        /** @brief Names, sorted, each once. */
        std::vector<std::string> fields;
    };

    /** @brief Reads of physics output names that the set served (hits) and that physics served (misses). */
    struct Statistics
    {
        uint64_t hits = 0;
        uint64_t misses = 0;
    };

    static constexpr uint64_t s_kExpiry = 600;
    static constexpr size_t s_kPairLimit = 65'536;

    explicit PublishSet(uint64_t expiry = s_kExpiry, size_t pairLimit = s_kPairLimit);

    /**
     * @brief Adds a declared entry of @p owner; repeated prims are ignored, and declaring it again, or with no prims,
     * has no effect.
     */
    void declare(const void* owner, const std::vector<std::string>& paths, const std::string& field);

    /** @brief Drops every entry of @p owner. */
    void release(const void* owner);

    /**
     * @brief Adds, or touches, the anonymous entry of a read that physics served, and counts it as a miss.
     * @return Whether the entry is in the set afterwards: false while not attached, for no prims, or when the bound
     * dropped it.
     */
    bool joinMiss(const void* owner, const std::vector<std::string>& paths, const std::string& field);

    /** @brief Counts a read that the set served as a hit, and touches @p owner's anonymous entry of it, if any. */
    void touch(const void* owner, const std::vector<std::string>& paths, const std::string& field);

    /** @brief Whether the set holds no pair. */
    bool empty() const;

    /** @brief Copies the pairs, grouped by equal prim lists, sorted by prims. */
    std::vector<Group> snapshot() const;

    /** @brief Starts an attachment, unique in the process: publications stamp pairs with it, and reads may join. */
    void attach(uint64_t attachment);

    /** @brief Ends @p attachment, if current: drops every anonymous entry and every stamp. */
    void detach(uint64_t attachment);

    /**
     * @brief Records a successful publication of @p attachment, if current: stamps each written pair still in the set,
     * counts the publication, and drops anonymous entries that expire with it.
     * @param[in] time The engine's data time that the publication holds, in nanoseconds: the activation's time for a
     * step, zero for initialization.
     */
    void published(
        uint64_t attachment, const std::vector<Group>& written, uint64_t generation, uint64_t ordinal, int64_t time);

    /**
     * @brief Whether every pair of a selection is stamped by the current attachment at @p generation, while hits are
     * enabled: the check of isFresh() without the rows' ordinals, which a reader makes before it reads the stage, so a
     * read the set cannot serve costs no stage read. False for an empty selection.
     */
    bool isStamped(const std::string& field, const std::vector<std::string>& paths, uint64_t generation) const;

    /**
     * @brief Whether the stage's rows of a selection are physics' state now: every pair stamped by the current
     * attachment, at @p generation, with the ordinal of its row (@p rowOrdinals, one per path). False for an empty
     * selection or a row count that differs.
     * @param[out] time When not null and fresh, the engine data time of the rows' publication (published()).
     */
    bool isFresh(const std::string& field,
                 const std::vector<std::string>& paths,
                 uint64_t generation,
                 const std::vector<uint64_t>& rowOrdinals,
                 int64_t* time = nullptr) const;

    /**
     * @brief Counts of the hits and misses recorded so far (touch(), joinMiss()), for tests and the hit-rate
     * measurement.
     */
    Statistics statistics() const;

    /**
     * @brief For tests and the hit-rate measurement: while not @p enabled, isFresh() is false, so every read is the
     * engine's read, as before the set stamps a pair; publication is unchanged. Enabled by default.
     */
    void setHitsEnabled(bool enabled);

    PublishSet(const PublishSet&) = delete;
    PublishSet& operator=(const PublishSet&) = delete;

private:
    struct Stamp
    {
        uint64_t attachment = 0;
        uint64_t generation = 0;
        uint64_t ordinal = 0;
        int64_t time = 0;
    };
    struct Pair
    {
        size_t references = 0;
        std::optional<Stamp> stamp;
    };
    /** @brief Owner, name, prims (deduplicated, in first-listed order), and whether the entry is declared. */
    using EntryKey = std::tuple<const void*, std::string, std::vector<std::string>, bool>;
    struct Entry
    {
        /** @brief Position in m_order, for anonymous entries. */
        std::list<const EntryKey*>::iterator order;
        /** @brief Publications counted when the entry was last touched. */
        uint64_t touched = 0;
    };

    void _addPairs(const EntryKey& key);
    void _erase(std::map<EntryKey, Entry>::iterator entry);
    void _evictOverLimit();
    /** @brief isFresh() without its lock, and without the ordinal check when @p rowOrdinals is null. */
    bool _stamped(const std::string& field,
                  const std::vector<std::string>& paths,
                  uint64_t generation,
                  const std::vector<uint64_t>* rowOrdinals,
                  int64_t* time) const;

    const uint64_t m_expiry;
    const size_t m_pairLimit;
    mutable std::mutex m_mutex;
    std::map<EntryKey, Entry> m_entries;
    /** @brief Anonymous entries, least recently touched first. */
    std::list<const EntryKey*> m_order;
    /** @brief Pairs by name, then prim. */
    std::map<std::string, std::map<std::string, Pair>> m_pairs;
    size_t m_pairCount = 0;
    uint64_t m_publications = 0;
    Statistics m_statistics;
    bool m_hitsEnabled = true;
    std::optional<uint64_t> m_attachment;
};

/**
 * @brief Gets the publish set of a stage, for tests and P3's declarations; null unless a local context over the stage
 * is in the simulation phase. The set keeps its publisher alive.
 */
ISAACSIM_CONTEXT_LOCAL_API std::shared_ptr<PublishSet> findPublishSet(int64_t stageId);

} // namespace details
/// @endcond
} // namespace local
} // namespace context
} // namespace isaacsim
