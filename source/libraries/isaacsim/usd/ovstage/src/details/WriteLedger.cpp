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

#include "WriteLedger.hpp"

#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

namespace
{

// Ranges kept above the frontier before the oldest are merged into at most two, one up to the newest write reads may
// miss and one after it, which only widens the bound of the values they cover, for a stage sealed many times without a
// read of publication ordinals.
constexpr size_t g_kMaxRanges = 4096;

/**
 * @brief The watermarks a foreign write of a kind raises, as WorldState::recordForeignWrites() documents them; one
 * without range history raises every watermark, which _addUntracked() adds.
 */
WatermarkBreaks foreignBreaks(common::ovstage::ForeignWriteKind kind)
{
    switch (kind)
    {
    case common::ovstage::ForeignWriteKind::eStructure:
    case common::ovstage::ForeignWriteKind::eRecreatedValues:
        return g_kStructureBreaks;
    case common::ovstage::ForeignWriteKind::eExistingValues:
        return g_kPoseBreaks;
    case common::ovstage::ForeignWriteKind::eContinuedTransformJournal:
    case common::ovstage::ForeignWriteKind::eNoSceneInput:
        return {};
    }
    // An unknown kind may have written anything.
    return g_kStructureBreaks;
}

} // namespace

void WriteLedger::start(uint64_t floor)
{
    const auto at = static_cast<int64_t>(floor);
    std::lock_guard<std::mutex> lock(m_mutex);
    m_accounted = at;
    // Writes before the start, such as an import's population, may be ones change-range reads miss.
    _addUntracked(std::numeric_limits<int64_t>::min(), at, true, g_kAllBreaks);
}

void WriteLedger::recordWrites(uint64_t column, const std::vector<uint64_t>& prims, uint64_t ordinal)
{
    const auto at = static_cast<int64_t>(ordinal);
    std::lock_guard<std::mutex> lock(m_mutex);
    auto& written = m_writes[column];
    for (const auto prim : prims)
    {
        auto& newest = written[prim];
        newest = std::max(newest, at);
    }
}

std::vector<int64_t> WriteLedger::readNewestWrites(uint64_t column, const std::vector<uint64_t>& prims) const
{
    std::vector<int64_t> newest(prims.size(), std::numeric_limits<int64_t>::min());
    std::lock_guard<std::mutex> lock(m_mutex);
    if (const auto written = m_writes.find(column); written != m_writes.end())
    {
        for (size_t index = 0; index < prims.size(); ++index)
        {
            if (const auto found = written->second.find(prims[index]); found != written->second.end())
            {
                newest[index] = found->second;
            }
        }
    }
    return newest;
}

void WriteLedger::recordClones(const std::vector<std::string>& roots, uint64_t ordinal)
{
    const auto at = static_cast<int64_t>(ordinal);
    std::lock_guard<std::mutex> lock(m_mutex);
    for (const auto& root : roots)
    {
        auto& newest = m_clones[root];
        newest = std::max(newest, at);
    }
}

void WriteLedger::recordRemovals(const std::vector<uint64_t>& prims)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    for (auto written = m_writes.begin(); written != m_writes.end();)
    {
        for (const auto prim : prims)
        {
            written->second.erase(prim);
        }
        written = written->second.empty() ? m_writes.erase(written) : std::next(written);
    }
}

void WriteLedger::recordBreaks(uint64_t ordinal, WatermarkBreaks breaks)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    _raise(static_cast<int64_t>(ordinal), breaks);
}

void WriteLedger::recordClassifiedBreaks(uint64_t ordinal, WatermarkBreaks breaks, uint64_t presence)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    // A change since the write was classified may have removed a pair it took as holding a value.
    if (breaks.pose && m_presence.load(std::memory_order_relaxed) != presence)
    {
        breaks.structure = true;
    }
    _raise(static_cast<int64_t>(ordinal), breaks);
}

uint64_t WriteLedger::recordPresenceChange(uint64_t ordinal)
{
    const auto at = static_cast<int64_t>(ordinal);
    std::lock_guard<std::mutex> lock(m_mutex);
    const auto previous = m_presence.load(std::memory_order_relaxed);
    _raise(at, g_kStructureBreaks);
    _changePresence(at, at);
    return previous;
}

uint64_t WriteLedger::presenceGeneration() const noexcept
{
    return m_presence.load(std::memory_order_acquire);
}

void WriteLedger::recordUntracked(uint64_t ordinal, bool withoutRangeHistory, common::ovstage::ForeignWriteKind kind)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    // A write that recreates pairs adds them and removes none.
    _addUntracked(static_cast<int64_t>(ordinal), static_cast<int64_t>(ordinal), withoutRangeHistory,
                  foreignBreaks(kind), kind != common::ovstage::ForeignWriteKind::eRecreatedValues);
}

void WriteLedger::recordAuthoring(uint64_t nativeFloor, uint64_t ordinal, bool withoutRangeHistory)
{
    const auto at = static_cast<int64_t>(ordinal);
    std::lock_guard<std::mutex> lock(m_mutex);
    // Accounting for the floor first keeps only unsealed ordinals, however long authoring goes on without a read.
    _advance(static_cast<int64_t>(nativeFloor));
    // Authoring may define prims, apply schemas and give attributes their first values.
    _addUntracked(at, at, withoutRangeHistory, g_kStructureBreaks);
    // Ordinals a seal through WorldState already accounted for need no source.
    m_authored.erase(m_authored.begin(), m_authored.upper_bound(m_accounted));
    if (at > m_accounted)
    {
        m_authored.insert(at);
    }
}

LedgerSeal WriteLedger::sealing(uint64_t nativeFloor, uint64_t ordinal, SealedWrites writes)
{
    const auto floor = static_cast<int64_t>(nativeFloor);
    const auto at = static_cast<int64_t>(ordinal);
    std::lock_guard<std::mutex> lock(m_mutex);
    _advance(floor);
    // The native floor reached this far whether the seal succeeds or not.
    LedgerSeal seal;
    seal.previous = m_accounted;
    if (writes == SealedWrites::eUnknown && at > m_accounted)
    {
        // Another writer may have written past the ledger, at any ordinal, also ones WorldState objects wrote at, and
        // may have updated population, which change-range reads miss.
        _addUntracked(m_accounted + 1, at, true, g_kAllBreaks);
    }
    if (m_uncertain && at > m_accounted)
    {
        // Writes before exclusive use began are not known, so the seal may cover any of them.
        _raise(at, g_kAllBreaks);
        m_uncertain = false;
        seal.uncertain = true;
        m_presenceBreak = std::max(m_presenceBreak, at);
    }
    m_accounted = std::max(m_accounted, at);
    seal.presenceChanges.assign(m_presenceChanges.begin(), m_presenceChanges.upper_bound(at));
    seal.breaks.assign(m_pendingBreaks.begin(), m_pendingBreaks.upper_bound(at));
    _fold(at);
    // Watermarks a failed seal at a later ordinal raised may lie above this one; such a write is not readable at or
    // below this seal, and a watermark at the seal certifies no read below it.
    seal.record =
        StageInputRecord{ at, std::min(m_rangeBreak, at), std::min(m_poseBreak, at), std::min(m_structureBreak, at) };
    return seal;
}

void WriteLedger::sealFailed(const LedgerSeal& seal)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    // A later seal moved past it, and accounts for its ordinals again; the ranges added stay, which only widens bounds,
    // and so do the watermarks, which never decrease.
    if (m_accounted == seal.record.sealed)
    {
        m_accounted = seal.previous;
        // The changes and breaks wait for the next seal again, so a change of presence recorded before it still turns
        // a waiting pose break at or after the change into a structure break. The watermarks they raised stay.
        m_presenceChanges.insert(seal.presenceChanges.begin(), seal.presenceChanges.end());
        for (const auto& [ordinal, breaks] : seal.breaks)
        {
            auto& pending = m_pendingBreaks[ordinal];
            pending.range = pending.range || breaks.range;
            pending.pose = pending.pose || breaks.pose;
            pending.structure = pending.structure || breaks.structure;
        }
    }
    m_uncertain = m_uncertain || seal.uncertain;
}

void WriteLedger::markUncertain()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_uncertain = true;
    // Anything may have been removed before, at any ordinal; the seal that takes the uncertainty bounds where.
    _changePresence(std::numeric_limits<int64_t>::min(), std::numeric_limits<int64_t>::min());
}

bool WriteLedger::hasPresenceChangeSince(uint64_t ordinal) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    // The seal that takes the uncertainty counts as a change at an ordinal not yet known.
    return m_uncertain || m_presenceBreak >= static_cast<int64_t>(ordinal);
}

void WriteLedger::observeFloor(uint64_t nativeFloor)
{
    const auto floor = static_cast<int64_t>(nativeFloor);
    std::lock_guard<std::mutex> lock(m_mutex);
    _advance(floor);
}

std::vector<LedgerAnswer> WriteLedger::lookup(const std::vector<uint64_t>& columns,
                                              const std::vector<uint64_t>& prims,
                                              const std::vector<std::string>& paths,
                                              int64_t frontier,
                                              int64_t end,
                                              std::vector<UntrackedWrites>& ranges)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    _prune(frontier);
    ranges.clear();
    // Newest first; clipping to the read keeps that order.
    for (auto range = m_untracked.rbegin(); range != m_untracked.rend(); ++range)
    {
        if (range->low <= end)
        {
            ranges.push_back(*range);
            ranges.back().high = std::min(range->high, end);
        }
    }
    std::vector<LedgerAnswer> answers(prims.size());
    for (size_t index = 0; index < prims.size(); ++index)
    {
        auto& answer = answers[index];
        for (const auto column : columns)
        {
            if (const auto written = m_writes.find(column); written != m_writes.end())
            {
                if (const auto found = written->second.find(prims[index]); found != written->second.end())
                {
                    answer.tracked = std::max(answer.tracked, found->second);
                }
            }
        }
        // A clone wrote every value of its subtree.
        if (!m_clones.empty())
        {
            const std::string_view path = paths[index];
            for (size_t length = path.size(); length > 0; length = path.rfind('/', length - 1))
            {
                if (const auto found = m_clones.find(path.substr(0, length)); found != m_clones.end())
                {
                    answer.tracked = std::max(answer.tracked, found->second);
                }
            }
        }
        // A read refuses a value written after its ordinal, so such an entry cannot describe the value read.
        if (answer.tracked > end)
        {
            answer.tracked = std::numeric_limits<int64_t>::min();
        }
        answer.newer =
            static_cast<size_t>(std::find_if(ranges.begin(), ranges.end(),
                                             [&](const UntrackedWrites& range) { return range.high <= answer.tracked; }) -
                                ranges.begin());
        if (m_below && *m_below > answer.tracked)
        {
            answer.below = std::min(*m_below, end);
        }
    }
    return answers;
}

int64_t WriteLedger::newestMissable(int64_t frontier, int64_t end)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    _prune(frontier);
    // Ordered by their newest ordinal, so the first found from the newest, clipped to the read, is the newest.
    for (auto range = m_untracked.rbegin(); range != m_untracked.rend(); ++range)
    {
        if (range->withoutRangeHistory && range->low <= end)
        {
            return std::min(range->high, end);
        }
    }
    return std::numeric_limits<int64_t>::min();
}

size_t WriteLedger::size() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    size_t entries =
        m_untracked.size() + m_clones.size() + m_authored.size() + m_pendingBreaks.size() + m_presenceChanges.size();
    for (const auto& [column, written] : m_writes)
    {
        entries += written.size();
    }
    return entries;
}

void WriteLedger::_addUntracked(int64_t low, int64_t high, bool withoutRangeHistory, WatermarkBreaks breaks, bool removes)
{
    // Writes reads may miss can change any value, and remove anything.
    const auto raised = withoutRangeHistory ? g_kAllBreaks : breaks;
    _raise(high, raised);
    if (raised.structure && (removes || withoutRangeHistory))
    {
        _changePresence(low, high);
    }
    // Kept ordered by the newest ordinal, which seals add in order, so that a lookup needs no sort.
    const auto at = std::upper_bound(m_untracked.begin(), m_untracked.end(), high,
                                     [](int64_t value, const UntrackedWrites& kept) { return value < kept.high; });
    m_untracked.insert(at, UntrackedWrites{ low, high, withoutRangeHistory });
    if (m_untracked.size() > g_kMaxRanges)
    {
        // Merge the older half into at most two ranges, which only widens bounds: one up to the newest ordinal of
        // writes reads may miss, as such, and one after it, of writes they see.
        const auto merged = m_untracked.begin() + static_cast<std::ptrdiff_t>(m_untracked.size() / 2);
        auto mergedLow = std::numeric_limits<int64_t>::max();
        std::optional<int64_t> missable;
        for (auto range = m_untracked.begin(); range != merged; ++range)
        {
            mergedLow = std::min(mergedLow, range->low);
            if (range->withoutRangeHistory)
            {
                missable = std::max(missable.value_or(range->high), range->high);
            }
        }
        const auto mergedHigh = std::prev(merged)->high;
        m_untracked.erase(m_untracked.begin(), merged);
        // Inserted at the front newest first, so the two keep their order by newest ordinal.
        if (!missable || *missable < mergedHigh)
        {
            m_untracked.insert(
                m_untracked.begin(), UntrackedWrites{ missable ? *missable + 1 : mergedLow, mergedHigh, false });
        }
        if (missable)
        {
            m_untracked.insert(m_untracked.begin(), UntrackedWrites{ mergedLow, *missable, true });
        }
    }
}

void WriteLedger::_advance(int64_t floor)
{
    if (floor <= m_accounted)
    {
        return;
    }
    // Another writer sealed past the ledger, at any ordinal, also ones WorldState objects wrote at, and may have
    // updated population, which change-range reads miss. Ordinals authoring took have their ranges as it recorded them:
    // it records before its native seal, under this lock, and a reader reads the native floor after that seal and then
    // takes this lock, so every ordinal authoring took up to the floor is in m_authored here. An authored ordinal that
    // an unknown native writer wrote at too keeps authoring's flag: such writes are no part of the contract, and the
    // ordinal stays untracked, as its range recorded it, so values written before it are still bounded there.
    auto low = m_accounted + 1;
    for (auto authored = m_authored.lower_bound(low); authored != m_authored.end() && *authored <= floor; ++authored)
    {
        if (*authored > low)
        {
            _addUntracked(low, *authored - 1, true, g_kAllBreaks);
        }
        low = *authored + 1;
    }
    if (low <= floor)
    {
        _addUntracked(low, floor, true, g_kAllBreaks);
    }
    m_authored.erase(m_authored.begin(), m_authored.upper_bound(floor));
    m_accounted = floor;
    // Breaks waiting up to the floor are covered now, so they wait no longer, however many floor advances pass
    // without a seal through WorldState.
    _fold(floor);
}

void WriteLedger::_prune(int64_t frontier)
{
    // The ranges are ordered by their newest ordinal, so those before the frontier come first, the newest of them last.
    const auto kept = std::lower_bound(m_untracked.begin(), m_untracked.end(), frontier,
                                       [](const UntrackedWrites& range, int64_t value) { return range.high < value; });
    if (kept != m_untracked.begin())
    {
        const auto high = std::prev(kept)->high;
        m_below = std::max(m_below.value_or(high), high);
    }
    m_untracked.erase(m_untracked.begin(), kept);
}

void WriteLedger::_raise(int64_t ordinal, WatermarkBreaks breaks)
{
    if (breaks.range)
    {
        breaks.pose = true;
        breaks.structure = true;
    }
    if (!breaks.pose && !breaks.structure)
    {
        return;
    }
    // A write after a waiting change of presence may give a pair the change added its first value.
    if (breaks.pose && !m_presenceChanges.empty() && ordinal >= *m_presenceChanges.begin())
    {
        breaks.structure = true;
    }
    if (ordinal > m_accounted)
    {
        // Folded in by the seal that covers it, so a record never names a break above its seal.
        auto& pending = m_pendingBreaks[ordinal];
        pending.range = pending.range || breaks.range;
        pending.pose = pending.pose || breaks.pose;
        pending.structure = pending.structure || breaks.structure;
        return;
    }
    // A break recorded late, at an ordinal accounted for already, still raises the watermarks.
    _raiseWatermarks(ordinal, breaks);
}

void WriteLedger::_fold(int64_t through)
{
    const auto end = m_pendingBreaks.upper_bound(through);
    for (auto pending = m_pendingBreaks.begin(); pending != end; ++pending)
    {
        _raiseWatermarks(pending->first, pending->second);
    }
    m_pendingBreaks.erase(m_pendingBreaks.begin(), end);
    m_presenceChanges.erase(m_presenceChanges.begin(), m_presenceChanges.upper_bound(through));
}

void WriteLedger::_changePresence(int64_t from, int64_t through)
{
    m_presence.fetch_add(1, std::memory_order_acq_rel);
    m_presenceBreak = std::max(m_presenceBreak, through);
    // A write at or after the change that took a pair as holding a value may have given a removed pair its value
    // again.
    for (auto pending = m_pendingBreaks.lower_bound(from); pending != m_pendingBreaks.end(); ++pending)
    {
        pending->second.structure = pending->second.structure || pending->second.pose;
    }
    if (from > m_accounted)
    {
        m_presenceChanges.insert(from);
    }
}

void WriteLedger::_raiseWatermarks(int64_t ordinal, WatermarkBreaks breaks)
{
    m_rangeBreak = breaks.range ? std::max(m_rangeBreak, ordinal) : m_rangeBreak;
    m_poseBreak = breaks.pose ? std::max(m_poseBreak, ordinal) : m_poseBreak;
    m_structureBreak = breaks.structure ? std::max(m_structureBreak, ordinal) : m_structureBreak;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
