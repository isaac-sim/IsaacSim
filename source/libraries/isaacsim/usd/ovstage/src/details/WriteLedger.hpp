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

#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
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
 * @brief Ordinals a stage may have been written at by writers outside WorldState, which keep no record of their prims.
 */
struct UntrackedWrites
{
    /** @brief Oldest ordinal of the range; the oldest possible ordinal for writes before the ledger started. */
    int64_t low = 0;
    /** @brief Newest ordinal of the range. */
    int64_t high = 0;
    /** @brief Whether change-range reads may miss some of the writes, which may have changed any value. */
    bool withoutRangeHistory = false;
};

/**
 * @brief Where the newest write of one prim's value may lie, as a WriteLedger knows it.
 */
struct LedgerAnswer
{
    /** @brief Newest ordinal a WorldState object wrote the value at, or the minimum if none it still knows. */
    int64_t tracked = std::numeric_limits<int64_t>::min();
    /**
     * @brief How many of the ranges WriteLedger::lookup() returns, which are ordered newest first, lie after
     * @ref tracked; writes there may be newer than it.
     */
    size_t newer = 0;
    /** @brief Newest ordinal below the retention frontier that untracked writes after @ref tracked may lie at. */
    std::optional<int64_t> below;
};

/**
 * @brief Which stage input watermarks a write raises to its ordinal.
 * @details A write that change-range reads may miss also raises the pose and structure watermarks.
 */
struct WatermarkBreaks
{
    /** @brief Change-range reads may miss the write. */
    bool range = false;
    /** @brief The write may change a value other than by continuing the run's transform journal. */
    bool pose = false;
    /** @brief The write may add or remove a prim, give a prim an attribute's first value, or change a type, schema or
     * parent. */
    bool structure = false;
};

/** @brief Breaks of a write that may change any value without range history: every watermark. */
inline constexpr WatermarkBreaks g_kAllBreaks{ true, true, true };
/** @brief Breaks of a write that may change the structure of the stage. */
inline constexpr WatermarkBreaks g_kStructureBreaks{ false, true, true };
/** @brief Breaks of a write that only changes values of existing (prim, attribute) pairs. */
inline constexpr WatermarkBreaks g_kPoseBreaks{ false, true, false };
/** @brief Breaks of a write that adds a prim holding no scene input. */
inline constexpr WatermarkBreaks g_kStructureOnlyBreaks{ false, false, true };

/**
 * @brief A stage input record: the ordinal a seal covers and the newest ordinal, at or below it, of each kind of
 * break the ledger accounted for through it.
 * @details 0 <= rangeBreak <= min(poseBreak, structureBreak), and every break is at most sealed.
 */
struct StageInputRecord
{
    /** @brief Ordinal of the seal. */
    int64_t sealed = 0;
    /** @brief Newest ordinal of a write change-range reads may miss. */
    int64_t rangeBreak = 0;
    /** @brief Newest ordinal of a write that breaks the pose-only contract. */
    int64_t poseBreak = 0;
    /** @brief Newest ordinal of a write that may change the structure of the stage. */
    int64_t structureBreak = 0;
};

/**
 * @brief What WriteLedger::sealing() accounted for, which WriteLedger::sealFailed() takes back.
 */
struct LedgerSeal
{
    /** @brief Floor accounted for before the seal. */
    int64_t previous = 0;
    /** @brief Whether the seal took the uncertainty that WriteLedger::markUncertain() left. */
    bool uncertain = false;
    /** @brief The waiting changes of presence the seal covered, which a failed seal leaves waiting again. */
    std::vector<int64_t> presenceChanges;
    /** @brief The waiting breaks the seal covered, by ordinal, which a failed seal leaves waiting again. */
    std::vector<std::pair<int64_t, WatermarkBreaks>> breaks;
    /** @brief The stage input record of the seal. */
    StageInputRecord record;
};

/**
 * @brief The writes of a stage's WorldState objects, by column and prim, and the ordinals other writers may have
 * written at, so that reads of publication ordinals can tell most prims' newest writes without native reads.
 * @details Prims and columns are native ids: a column is the token of the name a value is stored under, so that aliases
 * share it. A table entry keeps the newest ordinal a WorldState object wrote a value at, whatever the retention of the
 * native change history. Ordinals that writers outside WorldState may have written any value at are kept as ranges
 * while they lie within the retained history, and as the newest such ordinal below it afterwards. Every prim's value is
 * covered: the ledger starts, as its stage opens, with every ordinal up to the floor then as untracked. Its memory
 * holds one entry per (column, prim) written and not removed since, one per distinct clone root, which removals keep
 * since the root's descendants still hold the cloned values, at most a few thousand ranges, and one entry per
 * ordinal above the accounted floor that holds a break or a change of presence waiting for a seal. Thread-safe; its
 * lock is a leaf.
 *
 * The ledger also keeps the stage input watermarks: the newest ordinal of each kind of break (WatermarkBreaks) that a
 * seal covered. Breaks recorded at ordinals above the accounted floor wait for the seal that covers them; the
 * watermarks never decrease, also when a seal fails. Every untracked range raises them by its writer's kind: the
 * stage's start and seals that may cover any writer raise every watermark, authoring pose and structure (and range
 * when change-range reads may miss it), and floor advances no writer recorded every watermark, found by the seal or
 * the observeFloor() that accounts for them.
 *
 * Its presence generation counts the changes that may have removed (prim, attribute) pairs, so that a WorldState
 * object takes a pair it saw holding a value as still holding one only while the generation stays the same: every
 * untracked range that raises the structure watermark, except a foreign write of
 * common::ovstage::ForeignWriteKind::eRecreatedValues, which removes nothing, markUncertain() and
 * recordPresenceChange() change it. A change at an ordinal also turns the waiting pose breaks at or after that ordinal
 * into structure breaks, since such a write may have given a removed pair its value again; recordClassifiedBreaks()
 * does so for a write classified before a change. Until a floor advance covers a waiting change, every break recorded
 * at or after it that raises pose also raises structure: a write at a later ordinal submitted before a clone may give
 * the clone's pair its first value at that ordinal, also when its writer reports it as existing values only after the
 * clone.
 */
class WriteLedger
{
public:
    /**
     * @brief Start the ledger when its stage opens, before any other call: values written at or below the floor are
     * untracked, as writes change-range reads may miss.
     * @param[in] floor Native write floor.
     */
    void start(uint64_t floor);

    /**
     * @brief Record the writes of one column of prims at an ordinal by a WorldState object.
     * @param[in] column Native token of the stored column name.
     * @param[in] prims Native prim ids.
     * @param[in] ordinal Write ordinal.
     */
    void recordWrites(uint64_t column, const std::vector<uint64_t>& prims, uint64_t ordinal);

    /**
     * @brief The newest ordinal at which a WorldState object wrote each prim's value of a column, as recordWrites()
     * recorded it and recordRemovals() left it.
     * @param[in] column Native token of the stored column name.
     * @param[in] prims Native prim ids.
     * @return One ordinal per prim, or the minimum for a prim the ledger holds no write of.
     */
    std::vector<int64_t> readNewestWrites(uint64_t column, const std::vector<uint64_t>& prims) const;

    /**
     * @brief Record subtrees that a WorldState object cloned, every value of which it wrote at an ordinal.
     * @param[in] roots Absolute paths of the subtree roots.
     * @param[in] ordinal Clone ordinal.
     */
    void recordClones(const std::vector<std::string>& roots, uint64_t ordinal);

    /**
     * @brief Record that a WorldState object removed prims, forgetting their writes; descendants are not removed, and
     * keep the clone they may belong to, so clone roots stay recorded.
     * @param[in] prims Native prim ids.
     */
    void recordRemovals(const std::vector<uint64_t>& prims);

    /**
     * @brief Record that a write at an ordinal raises stage input watermarks.
     * @details Record before the write completes and before any seal covers the ordinal. A break at or below the
     * accounted floor raises the watermarks at once.
     * @param[in] ordinal Write ordinal.
     * @param[in] breaks Watermarks the write raises; a range break also raises pose and structure.
     */
    void recordBreaks(uint64_t ordinal, WatermarkBreaks breaks);

    /**
     * @brief Record the breaks of a WorldState write that took pairs as holding a value as of a presence generation.
     * @details As recordBreaks(), except that a pose break also raises the structure watermark when the presence
     * generation changed since @p presence, as the change may have removed such a pair.
     * @param[in] ordinal Write ordinal.
     * @param[in] breaks Watermarks the write raises if every pair it took as holding a value still holds one.
     * @param[in] presence presenceGeneration() read before the write was classified.
     */
    void recordClassifiedBreaks(uint64_t ordinal, WatermarkBreaks breaks, uint64_t presence);

    /**
     * @brief Record that a WorldState object adds or removes prims at an ordinal, by a clone or a removal: it raises
     * the pose and structure watermarks and changes the presence generation.
     * @details Record before the change is submitted.
     * @param[in] ordinal Ordinal of the change.
     * @return The presence generation before the change. The one after it is one more, which the caller may take as
     * current for the pairs it knows the change kept.
     */
    uint64_t recordPresenceChange(uint64_t ordinal);

    /**
     * @brief The presence generation, which changes whenever a write may have removed (prim, attribute) pairs.
     * @return The generation.
     */
    uint64_t presenceGeneration() const noexcept;

    /**
     * @brief Record that a writer outside WorldState wrote, or may have written, any value at an ordinal.
     * @details The watermarks it raises follow @p kind: common::ovstage::ForeignWriteKind::eStructure and
     * common::ovstage::ForeignWriteKind::eRecreatedValues raise pose and structure,
     * common::ovstage::ForeignWriteKind::eExistingValues pose, and the other kinds none; @p withoutRangeHistory raises
     * every watermark whatever the kind. Every kind that raises structure but
     * common::ovstage::ForeignWriteKind::eRecreatedValues changes the presence generation, and so does @p
     * withoutRangeHistory.
     * @param[in] ordinal The ordinal.
     * @param[in] withoutRangeHistory Whether change-range reads may miss some of its writes.
     * @param[in] kind What the writer may have written.
     */
    void recordUntracked(uint64_t ordinal, bool withoutRangeHistory, common::ovstage::ForeignWriteKind kind);

    /**
     * @brief Record that authoring outside WorldState took an ordinal, which it seals natively itself.
     * @details As recordUntracked() of common::ovstage::ForeignWriteKind::eStructure, and a native floor advance that
     * covers the ordinal keeps its flag for it instead of taking it as another writer's, which may have updated
     * population. Record before the native seal.
     * @param[in] nativeFloor Native floor when authoring took the ordinal, which the ledger accounts for first.
     * @param[in] ordinal The ordinal.
     * @param[in] withoutRangeHistory Whether change-range reads may miss some of its writes, as of a population update.
     */
    void recordAuthoring(uint64_t nativeFloor, uint64_t ordinal, bool withoutRangeHistory);

    /**
     * @brief Account for a seal about to advance the floor, before the native advance, so that no read sees the floor
     * above an ordinal before the ledger covers it.
     * @param[in] nativeFloor Native floor before the advance; ordinals up to it that the ledger has not accounted for
     *            were sealed by another writer, and are untracked: those recordAuthoring() recorded as it recorded
     * them, the others as writes change-range reads may miss, since such a writer may have updated population.
     * @param[in] ordinal Ordinal to seal.
     * @param[in] writes Which writers wrote the ordinals the seal covers; SealedWrites::eUnknown raises every
     * watermark to @p ordinal.
     * @return What the seal accounted for: the floor accounted for before, which sealFailed() restores, and the stage
     * input record of the seal, whose watermarks are those of every break at or below @p ordinal, each at most
     * @p ordinal. After markUncertain(), the first seal above the accounted floor raises every watermark to its
     * ordinal.
     */
    LedgerSeal sealing(uint64_t nativeFloor, uint64_t ordinal, SealedWrites writes);

    /**
     * @brief Undo the accounting of a seal whose native advance failed, so a later seal covers its ordinals again.
     * @details The watermarks stay as the seal raised them, and an uncertainty the seal took returns for the next
     * seal. Unless a later seal moved past it, the breaks and changes of presence it covered wait for the next seal
     * again.
     * @param[in] seal What sealing() returned for the seal.
     */
    void sealFailed(const LedgerSeal& seal);

    /**
     * @brief Make the next seal above the accounted floor raise every watermark to its ordinal, as writes before it
     * are not known, such as when exclusive use of the stage begins. Also changes the presence generation.
     */
    void markUncertain();

    /**
     * @brief Whether a change of the presence generation may lie at or after an ordinal, sealed or waiting for a seal.
     * @details Each change counts at the newest ordinal it may have written at: a clone's or removal's own ordinal,
     * and the newest ordinal of an untracked range that changed presence. True for every ordinal while the uncertainty
     * that markUncertain() left waits for a seal, and the seal that takes it counts as a change at its ordinal.
     * @param[in] ordinal Oldest ordinal to consider.
     * @return True if such a change may lie at or above @p ordinal, or an uncertainty waits for a seal.
     */
    bool hasPresenceChangeSince(uint64_t ordinal) const;

    /**
     * @brief Account for a native floor that another writer may have advanced: ordinals up to it that the ledger has
     * not accounted for are untracked, as sealing() takes them.
     * @param[in] nativeFloor Native floor.
     */
    void observeFloor(uint64_t nativeFloor);

    /**
     * @brief Look up where the newest writes of prims' values of some columns may lie, read at an ordinal.
     * @param[in] columns Native tokens of the columns that make up the value.
     * @param[in] prims Native prim ids.
     * @param[in] paths Absolute path of each prim.
     * @param[in] frontier Oldest ordinal whose changes native change-range reads tell apart.
     * @param[in] end Ordinal of the read.
     * @param[out] ranges The untracked ranges at or after @p frontier, clipped to @p end, newest first.
     * @return One answer per prim.
     */
    std::vector<LedgerAnswer> lookup(const std::vector<uint64_t>& columns,
                                     const std::vector<uint64_t>& prims,
                                     const std::vector<std::string>& paths,
                                     int64_t frontier,
                                     int64_t end,
                                     std::vector<UntrackedWrites>& ranges);

    /**
     * @brief The newest ordinal, at or after @p frontier and at most @p end, at which a write that change-range reads
     * may miss may lie.
     * @param[in] frontier Oldest ordinal whose changes native change-range reads tell apart.
     * @param[in] end Ordinal of the read.
     * @return The ordinal, or the minimum if no such write may lie there.
     */
    int64_t newestMissable(int64_t frontier, int64_t end);

    /**
     * @brief The number of entries the ledger holds: written (column, prim) pairs, clone roots, untracked ranges,
     * authored ordinals not yet sealed, ordinals whose breaks wait for a seal and ordinals of changes of presence
     * that wait for one.
     * Its memory is bounded by these, which tests check.
     */
    size_t size() const;

private:
    void _addUntracked(int64_t low, int64_t high, bool withoutRangeHistory, WatermarkBreaks breaks, bool removes = true);
    void _advance(int64_t floor);
    void _prune(int64_t frontier);
    void _raise(int64_t ordinal, WatermarkBreaks breaks);
    void _fold(int64_t through);
    void _raiseWatermarks(int64_t ordinal, WatermarkBreaks breaks);
    void _changePresence(int64_t from, int64_t through);

    mutable std::mutex m_mutex;
    // Newest floor accounted for: WorldState writes at or below it are recorded, and every other writer's ordinals are
    // untracked.
    int64_t m_accounted = std::numeric_limits<int64_t>::min();
    // Newest write ordinal by column and prim.
    std::unordered_map<uint64_t, std::unordered_map<uint64_t, int64_t>> m_writes;
    // Clone ordinal by subtree root path.
    std::map<std::string, int64_t, std::less<>> m_clones;
    // Ordinals after the accounted floor that authoring took, whose untracked ranges are recorded.
    std::set<int64_t> m_authored;
    // Untracked ranges, by their newest ordinal, oldest first.
    std::vector<UntrackedWrites> m_untracked;
    // Newest untracked ordinal below the pruned frontier.
    std::optional<int64_t> m_below;
    // Newest ordinal of each kind of break folded in by seals and floor advances.
    int64_t m_rangeBreak = 0;
    int64_t m_poseBreak = 0;
    int64_t m_structureBreak = 0;
    // Breaks recorded above the accounted floor, by ordinal, until a seal covers them.
    std::map<int64_t, WatermarkBreaks> m_pendingBreaks;
    // Ordinals above the accounted floor at which presence changed, until a floor advance covers them.
    std::set<int64_t> m_presenceChanges;
    // Whether the next seal above the accounted floor raises every watermark to its ordinal.
    bool m_uncertain = false;
    // Newest ordinal a change of the presence generation may have written at, sealed or not; never decreases.
    int64_t m_presenceBreak = std::numeric_limits<int64_t>::min();
    // Counts the changes that may have removed (prim, attribute) pairs; written under m_mutex, read without it.
    std::atomic<uint64_t> m_presence{ 0 };
};

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
