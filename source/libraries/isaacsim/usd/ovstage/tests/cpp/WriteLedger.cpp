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

#include "../../src/details/WriteLedger.cpp" // Internal ledger; the module does not export it.

#include "../../src/details/WriteLedger.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

using isaacsim::common::ovstage::ForeignWriteKind;
using isaacsim::usd::ovstage::SealedWrites;
using isaacsim::usd::ovstage::details::g_kAllBreaks;
using isaacsim::usd::ovstage::details::g_kPoseBreaks;
using isaacsim::usd::ovstage::details::g_kStructureBreaks;
using isaacsim::usd::ovstage::details::g_kStructureOnlyBreaks;
using isaacsim::usd::ovstage::details::LedgerAnswer;
using isaacsim::usd::ovstage::details::StageInputRecord;
using isaacsim::usd::ovstage::details::UntrackedWrites;
using isaacsim::usd::ovstage::details::WatermarkBreaks;
using isaacsim::usd::ovstage::details::WriteLedger;

namespace
{

constexpr uint64_t g_kMass = 11;
constexpr uint64_t g_kSize = 12;
constexpr auto g_kNone = std::numeric_limits<int64_t>::min();

/** @brief Look up prims 1..count, at paths /P1.., of one column. */
std::vector<LedgerAnswer> lookUp(WriteLedger& ledger,
                                 uint64_t column,
                                 int64_t frontier,
                                 int64_t end,
                                 std::vector<UntrackedWrites>& ranges,
                                 size_t count = 2)
{
    std::vector<uint64_t> prims;
    std::vector<std::string> paths;
    for (uint64_t prim = 1; prim <= count; ++prim)
    {
        prims.push_back(prim);
        paths.push_back("/P" + std::to_string(prim));
    }
    return ledger.lookup({ column }, prims, paths, frontier, end, ranges);
}

/** @brief A record as {sealed, range, pose, structure}, for comparisons. */
std::array<int64_t, 4> values(const StageInputRecord& record)
{
    return { record.sealed, record.rangeBreak, record.poseBreak, record.structureBreak };
}

std::vector<std::pair<int64_t, int64_t>> spans(const std::vector<UntrackedWrites>& ranges)
{
    std::vector<std::pair<int64_t, int64_t>> result;
    for (const auto& range : ranges)
    {
        result.emplace_back(range.low, range.high);
    }
    return result;
}

} // namespace

TEST_SUITE("WriteLedger")
{
    TEST_CASE("Values before the start are untracked, and recorded writes are tracked")
    {
        WriteLedger ledger;
        ledger.start(10);
        ledger.recordWrites(g_kMass, { 1 }, 12);
        ledger.sealing(10, 12, SealedWrites::eWorldStateOnly);
        std::vector<UntrackedWrites> ranges;
        const auto answers = lookUp(ledger, g_kMass, 0, 12, ranges);
        CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { g_kNone, 10 } });
        CHECK(answers[0].tracked == 12);
        CHECK(answers[0].newer == 0);
        CHECK(answers[1].tracked == g_kNone);
        CHECK(answers[1].newer == 1);
        // Writes before the start, such as an import's population, may be ones change-range reads miss.
        CHECK(ranges[0].withoutRangeHistory);
    }

    TEST_CASE("The newest write of each prim's column is what WorldState objects recorded and removals left")
    {
        WriteLedger ledger;
        ledger.start(0);
        CHECK(ledger.readNewestWrites(g_kMass, { 1 }) == std::vector<int64_t>{ g_kNone });
        ledger.recordWrites(g_kMass, { 1, 2 }, 5);
        ledger.recordWrites(g_kMass, { 1 }, 7);
        ledger.recordWrites(g_kMass, { 1 }, 6);
        CHECK(ledger.readNewestWrites(g_kMass, { 2, 1, 3 }) == std::vector<int64_t>{ 5, 7, g_kNone });
        ledger.recordRemovals({ 1 });
        CHECK(ledger.readNewestWrites(g_kMass, { 1, 2 }) == std::vector<int64_t>{ g_kNone, 5 });
    }

    TEST_CASE("A seal by any writer makes every ordinal it covers untracked, also those WorldState wrote at")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordWrites(g_kMass, { 1 }, 3);
        ledger.sealing(0, 7, SealedWrites::eUnknown);
        std::vector<UntrackedWrites> ranges;
        const auto answers = lookUp(ledger, g_kMass, 1, 7, ranges);
        CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { 1, 7 } });
        // Such a writer may have updated population, which change-range reads miss.
        CHECK(ranges[0].withoutRangeHistory);
        // Another writer may have written prim 1 after its write at 3.
        CHECK(answers[0].tracked == 3);
        CHECK(answers[0].newer == 1);
        // The range before the frontier is folded into the newest ordinal below it.
        CHECK_FALSE(answers[0].below);
        CHECK(*answers[1].below == 0);
    }

    TEST_CASE("Another writer's recorded ordinal is untracked, for every column")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordUntracked(4, false, ForeignWriteKind::eStructure);
        ledger.recordUntracked(6, true, ForeignWriteKind::eStructure);
        ledger.sealing(0, 8, SealedWrites::eWorldStateOnly);
        std::vector<UntrackedWrites> ranges;
        for (const auto column : { g_kMass, g_kSize })
        {
            lookUp(ledger, column, 1, 8, ranges);
            CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { 6, 6 }, { 4, 4 } });
            CHECK(ranges[0].withoutRangeHistory);
            CHECK_FALSE(ranges[1].withoutRangeHistory);
        }
        // Ranges are clipped to the read, and those after it are not returned.
        lookUp(ledger, g_kSize, 1, 5, ranges);
        CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { 4, 4 } });
    }

    TEST_CASE("A floor another writer advanced makes every ordinal up to it untracked, which range reads may miss")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordWrites(g_kMass, { 1 }, 2);
        ledger.observeFloor(5);
        std::vector<UntrackedWrites> ranges;
        lookUp(ledger, g_kMass, 1, 5, ranges);
        CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { 1, 5 } });
        CHECK(ranges[0].withoutRangeHistory);
        // A seal finds the same before it accounts for its own ordinals.
        ledger.sealing(8, 9, SealedWrites::eWorldStateOnly);
        lookUp(ledger, g_kMass, 1, 9, ranges);
        CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { 6, 8 }, { 1, 5 } });
        CHECK(ranges[0].withoutRangeHistory);
        // A seal that covers any writer adds its own ordinals the same way.
        ledger.sealing(9, 11, SealedWrites::eUnknown);
        lookUp(ledger, g_kMass, 1, 11, ranges);
        CHECK(spans(ranges).front() == std::pair<int64_t, int64_t>{ 10, 11 });
        CHECK(ranges[0].withoutRangeHistory);
    }

    TEST_CASE("A floor advance keeps the ordinals authoring recorded as it recorded them")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordAuthoring(0, 3, false);
        ledger.recordAuthoring(0, 5, true);
        ledger.observeFloor(7);
        std::vector<UntrackedWrites> ranges;
        lookUp(ledger, g_kMass, 1, 7, ranges);
        CHECK(spans(ranges) ==
              std::vector<std::pair<int64_t, int64_t>>{ { 6, 7 }, { 5, 5 }, { 4, 4 }, { 3, 3 }, { 1, 2 } });
        std::vector<bool> missable;
        for (const auto& range : ranges)
        {
            missable.push_back(range.withoutRangeHistory);
        }
        // Authoring at 3 is seen by change reads; every ordinal no writer recorded may hold population updates.
        CHECK(missable == std::vector<bool>{ true, true, true, false, true });
        CHECK(ledger.newestMissable(1, 3) == 2);
        // A floor accounted for once is not accounted for again.
        ledger.recordAuthoring(7, 9, false);
        ledger.observeFloor(9);
        lookUp(ledger, g_kMass, 1, 9, ranges);
        CHECK(spans(ranges).front() == std::pair<int64_t, int64_t>{ 9, 9 });
        CHECK(spans(ranges)[1] == std::pair<int64_t, int64_t>{ 8, 8 });
        CHECK_FALSE(ranges[0].withoutRangeHistory);
    }

    TEST_CASE("Authoring that its own seals follow keeps no ordinal it took, however long it goes on")
    {
        WriteLedger ledger;
        ledger.start(0);
        for (uint64_t ordinal = 1; ordinal <= 5000; ++ordinal)
        {
            ledger.recordAuthoring(ordinal - 1, ordinal, false);
        }
        // The ranges merge past a few thousand, and only the last ordinal and its break wait for its seal.
        CHECK(ledger.size() <= 4097 + 2);
    }

    TEST_CASE("A failed seal leaves its ordinals for the next seal to account for")
    {
        WriteLedger ledger;
        ledger.start(0);
        const auto seal = ledger.sealing(0, 4, SealedWrites::eWorldStateOnly);
        ledger.sealFailed(seal);
        ledger.sealing(0, 4, SealedWrites::eUnknown);
        std::vector<UntrackedWrites> ranges;
        lookUp(ledger, g_kMass, 1, 4, ranges);
        CHECK(spans(ranges) == std::vector<std::pair<int64_t, int64_t>>{ { 1, 4 } });
    }

    TEST_CASE("Clones cover their subtrees, removals forget prims but keep clones, and writes after the read do not count")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordWrites(g_kMass, { 1, 2 }, 2);
        ledger.recordWrites(g_kSize, { 1 }, 2);
        ledger.recordClones({ "/P2" }, 3);
        std::vector<UntrackedWrites> ranges;
        std::vector<uint64_t> prims{ 1, 2, 3 };
        std::vector<std::string> paths{ "/P1", "/P2", "/P2/Child" };
        auto answers = ledger.lookup({ g_kMass }, prims, paths, 0, 3, ranges);
        CHECK(answers[0].tracked == 2);
        CHECK(answers[1].tracked == 3);
        CHECK(answers[2].tracked == 3);
        // Removing P1 frees its entries and the column it alone held. Removing the clone root P2 frees its own entry
        // but keeps the clone, whose descendants still hold the values it wrote.
        const auto entries = ledger.size();
        ledger.recordRemovals({ 1 });
        CHECK(ledger.size() == entries - 2);
        ledger.recordRemovals({ 2 });
        CHECK(ledger.size() == entries - 3);
        answers = ledger.lookup({ g_kMass }, prims, paths, 0, 4, ranges);
        CHECK(answers[0].tracked == g_kNone);
        CHECK(answers[2].tracked == 3);
        ledger.recordWrites(g_kMass, { 1 }, 9);
        answers = ledger.lookup({ g_kMass }, prims, paths, 0, 5, ranges);
        CHECK(answers[0].tracked == g_kNone);
    }

    TEST_CASE("Ranges before the frontier fold into the newest ordinal below it")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordWrites(g_kMass, { 1 }, 1);
        ledger.recordWrites(g_kMass, { 2 }, 8);
        ledger.recordUntracked(3, false, ForeignWriteKind::eStructure);
        ledger.recordUntracked(5, false, ForeignWriteKind::eStructure);
        ledger.sealing(0, 8, SealedWrites::eWorldStateOnly);
        std::vector<UntrackedWrites> ranges;
        auto answers = lookUp(ledger, g_kMass, 6, 9, ranges);
        CHECK(ranges.empty());
        CHECK(*answers[0].below == 5);
        // A write after the newest folded ordinal needs no bound.
        CHECK_FALSE(answers[1].below);
        // Folding keeps the newest ordinal below the frontier as it moves.
        answers = lookUp(ledger, g_kSize, 9, 9, ranges);
        CHECK(*answers[0].below == 5);
    }

    TEST_CASE("Many ranges merge the oldest, which only widens bounds and keeps writes reads may miss apart")
    {
        // Ordinals flagged as writes reads may miss: none; one inside the first merged half; the newest of that half;
        // and one in each of two merges.
        const std::vector<std::vector<uint64_t>> cases{ {}, { 3 }, { 2048 }, { 3, 3000 } };
        for (const auto& flagged : cases)
        {
            CAPTURE(flagged.size());
            const auto count = flagged.size() > 1 ? 9000 : 5000;
            WriteLedger ledger;
            ledger.start(0);
            std::vector<UntrackedWrites> ranges;
            // A read past the start drops the range of the writes before it.
            lookUp(ledger, g_kMass, 1, 1, ranges);
            for (uint64_t ordinal = 1; ordinal <= static_cast<uint64_t>(count); ++ordinal)
            {
                ledger.recordUntracked(ordinal, std::find(flagged.begin(), flagged.end(), ordinal) != flagged.end(),
                                       ForeignWriteKind::eStructure);
            }
            // A seal covers the breaks waiting for one, and leaves the ranges as they are.
            ledger.sealing(0, count, SealedWrites::eWorldStateOnly);
            CHECK(ledger.size() <= 4097);
            lookUp(ledger, g_kMass, 1, count, ranges);
            CHECK(ranges.front().high == count);
            // Every ordinal stays covered, by ranges that are not empty and stay ordered by their newest ordinal; every
            // flagged one by a range of writes reads may miss.
            std::vector<bool> covered(static_cast<size_t>(count) + 1, false);
            for (size_t index = 0; index < ranges.size(); ++index)
            {
                const auto& range = ranges[index];
                REQUIRE(range.low <= range.high);
                CHECK((index == 0 || ranges[index - 1].high > range.high));
                for (auto ordinal = std::max<int64_t>(range.low, 1); ordinal <= range.high; ++ordinal)
                {
                    covered[static_cast<size_t>(ordinal)] = true;
                    const bool isFlagged =
                        std::find(flagged.begin(), flagged.end(), static_cast<uint64_t>(ordinal)) != flagged.end();
                    CHECK((!isFlagged || range.withoutRangeHistory));
                }
            }
            CHECK(std::all_of(covered.begin() + 1, covered.end(), [](bool value) { return value; }));
            const auto newest =
                flagged.empty() ? g_kNone : static_cast<int64_t>(*std::max_element(flagged.begin(), flagged.end()));
            CHECK(ledger.newestMissable(1, count) == newest);
            // Writes reads see are kept apart from those they may miss: the range after the newest flagged one is seen.
            if (!flagged.empty())
            {
                const auto after = std::find_if(ranges.rbegin(), ranges.rend(),
                                                [&](const UntrackedWrites& range)
                                                { return range.low <= newest + 1 && newest + 1 <= range.high; });
                REQUIRE(after != ranges.rend());
                CHECK_FALSE(after->withoutRangeHistory);
            }
        }
    }

    TEST_CASE("The newest write reads may miss is found within the retained history, at most at the read")
    {
        WriteLedger ledger;
        ledger.start(0);
        CHECK(ledger.newestMissable(1, 10) == g_kNone);
        ledger.recordUntracked(3, true, ForeignWriteKind::eStructure);
        ledger.recordUntracked(5, false, ForeignWriteKind::eStructure);
        ledger.sealing(0, 6, SealedWrites::eWorldStateOnly);
        CHECK(ledger.newestMissable(1, 6) == 3);
        CHECK(ledger.newestMissable(1, 2) == g_kNone);
        // A floor another writer advanced may hold such writes.
        ledger.observeFloor(9);
        CHECK(ledger.newestMissable(1, 9) == 9);
        CHECK(ledger.newestMissable(1, 8) == 8);
        // Before the frontier, change reads no longer tell, so the caller bounds such values itself.
        CHECK(ledger.newestMissable(4, 6) == g_kNone);
    }
}

TEST_SUITE("WriteLedger stage input watermarks")
{
    TEST_CASE("The start raises every watermark to its floor, also a floor of zero")
    {
        for (const uint64_t floor : { 0, 7 })
        {
            CAPTURE(floor);
            WriteLedger ledger;
            ledger.start(floor);
            const auto at = static_cast<int64_t>(floor);
            CHECK(values(ledger.sealing(floor, floor + 1, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ at + 1, at, at, at });
        }
    }

    TEST_CASE("Breaks wait for the seal that covers them, and a record names none above its seal")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordBreaks(2, g_kPoseBreaks);
        ledger.recordBreaks(3, g_kStructureBreaks);
        ledger.recordBreaks(5, WatermarkBreaks{ true, false, false });
        CHECK(values(ledger.sealing(0, 1, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 1, 0, 0, 0 });
        CHECK(values(ledger.sealing(1, 2, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 2, 0, 2, 0 });
        CHECK(values(ledger.sealing(2, 4, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 4, 0, 3, 3 });
        // A range break is a pose and structure break too.
        CHECK(values(ledger.sealing(4, 5, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 5, 5, 5, 5 });
        // A seal that covers no break keeps the watermarks.
        CHECK(values(ledger.sealing(5, 6, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 6, 5, 5, 5 });
    }

    TEST_CASE("A break recorded at an ordinal already sealed raises the watermarks at once")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.sealing(0, 4, SealedWrites::eWorldStateOnly);
        ledger.recordBreaks(3, g_kStructureBreaks);
        CHECK(values(ledger.sealing(4, 5, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 5, 0, 3, 3 });
    }

    TEST_CASE("A seal that may cover any writer raises every watermark to its ordinal")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.sealing(0, 2, SealedWrites::eWorldStateOnly);
        CHECK(values(ledger.sealing(2, 6, SealedWrites::eUnknown).record) == std::array<int64_t, 4>{ 6, 6, 6, 6 });
    }

    TEST_CASE("Floors other writers advanced between seals raise every watermark, also through observeFloor")
    {
        for (const bool observed : { false, true })
        {
            CAPTURE(observed);
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 2, SealedWrites::eWorldStateOnly);
            if (observed)
            {
                // A read finds the gap first; the next seal still reports it.
                ledger.observeFloor(4);
            }
            CHECK(values(ledger.sealing(4, 5, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 5, 4, 4, 4 });
        }
    }

    TEST_CASE("Authoring raises pose and structure, and range when change reads may miss it")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordAuthoring(0, 1, false);
        CHECK(values(ledger.sealing(1, 2, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 2, 0, 1, 1 });
        ledger.recordAuthoring(2, 3, true);
        CHECK(values(ledger.sealing(3, 4, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 4, 3, 3, 3 });
    }

    TEST_CASE("Foreign writes raise the watermarks of their kind, and every one without range history")
    {
        struct Case
        {
            ForeignWriteKind kind;
            bool withoutRangeHistory;
            std::array<int64_t, 4> expected;
        };
        const std::vector<Case> cases{
            { ForeignWriteKind::eStructure, false, { 2, 0, 1, 1 } },
            { ForeignWriteKind::eExistingValues, false, { 2, 0, 1, 0 } },
            { ForeignWriteKind::eContinuedTransformJournal, false, { 2, 0, 0, 0 } },
            { ForeignWriteKind::eNoSceneInput, false, { 2, 0, 0, 0 } },
            { ForeignWriteKind::eRecreatedValues, false, { 2, 0, 1, 1 } },
            { ForeignWriteKind::eStructure, true, { 2, 1, 1, 1 } },
            { ForeignWriteKind::eRecreatedValues, true, { 2, 1, 1, 1 } },
            { ForeignWriteKind::eExistingValues, true, { 2, 1, 1, 1 } },
            { ForeignWriteKind::eContinuedTransformJournal, true, { 2, 1, 1, 1 } },
            { ForeignWriteKind::eNoSceneInput, true, { 2, 1, 1, 1 } },
        };
        for (const auto& entry : cases)
        {
            CAPTURE(static_cast<int>(entry.kind));
            CAPTURE(entry.withoutRangeHistory);
            WriteLedger ledger;
            ledger.start(0);
            ledger.recordUntracked(1, entry.withoutRangeHistory, entry.kind);
            CHECK(values(ledger.sealing(0, 2, SealedWrites::eWorldStateOnly).record) == entry.expected);
        }
    }

    TEST_CASE("After markUncertain the next seal above the floor raises every watermark, once")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.sealing(0, 3, SealedWrites::eWorldStateOnly);
        ledger.markUncertain();
        // A seal that advances nothing leaves the uncertainty for the next one.
        CHECK(values(ledger.sealing(3, 3, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 3, 0, 0, 0 });
        CHECK(values(ledger.sealing(3, 4, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 4, 4, 4, 4 });
        CHECK(values(ledger.sealing(4, 5, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 5, 4, 4, 4 });
    }

    TEST_CASE("A failed seal keeps the watermarks and its uncertainty for the retry at the same ordinal")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordBreaks(2, g_kPoseBreaks);
        ledger.markUncertain();
        const auto failed = ledger.sealing(0, 2, SealedWrites::eWorldStateOnly);
        CHECK(values(failed.record) == std::array<int64_t, 4>{ 2, 2, 2, 2 });
        CHECK(failed.uncertain);
        ledger.sealFailed(failed);
        // The retry reports the same record: the uncertainty came back, and nothing was lowered.
        const auto retried = ledger.sealing(0, 2, SealedWrites::eWorldStateOnly);
        CHECK(values(retried.record) == std::array<int64_t, 4>{ 2, 2, 2, 2 });
        CHECK(retried.uncertain);
        // Without the uncertainty, a failed seal still keeps what it folded in.
        ledger.recordBreaks(3, g_kStructureBreaks);
        const auto second = ledger.sealing(2, 3, SealedWrites::eWorldStateOnly);
        ledger.sealFailed(second);
        CHECK(values(ledger.sealing(2, 3, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 3, 2, 3, 3 });
    }

    TEST_CASE("A seal below one that failed names no watermark above itself")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.recordBreaks(5, g_kAllBreaks);
        ledger.sealFailed(ledger.sealing(0, 5, SealedWrites::eWorldStateOnly));
        CHECK(values(ledger.sealing(0, 3, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 3, 3, 3, 3 });
        CHECK(values(ledger.sealing(3, 6, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 6, 5, 5, 5 });
    }

    TEST_CASE("Floor advances without a seal through WorldState fold the breaks they cover, however long they go on")
    {
        constexpr uint64_t count = 20000;
        SUBCASE("Authoring that seals natively")
        {
            WriteLedger ledger;
            ledger.start(0);
            for (uint64_t ordinal = 1; ordinal <= count; ++ordinal)
            {
                ledger.recordAuthoring(ordinal - 1, ordinal, false);
            }
            // Only the last ordinal and its break wait for a seal; every earlier one raised the watermarks.
            CHECK(ledger.size() <= 4097 + 2);
            CHECK(ledger.hasPresenceChangeSince(count));
            ledger.observeFloor(count);
            CHECK(ledger.size() <= 4097);
            const auto newest = static_cast<int64_t>(count);
            CHECK(values(ledger.sealing(count, count + 1, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ newest + 1, 0, newest, newest });
        }
        SUBCASE("Writes another writer seals, found by reads")
        {
            WriteLedger ledger;
            ledger.start(0);
            for (uint64_t ordinal = 1; ordinal <= count; ++ordinal)
            {
                ledger.recordBreaks(ordinal, g_kPoseBreaks);
                ledger.observeFloor(ordinal);
            }
            CHECK(ledger.size() <= 4097);
            const auto newest = static_cast<int64_t>(count);
            CHECK(values(ledger.sealing(count, count + 1, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ newest + 1, newest, newest, newest });
        }
    }

    TEST_CASE("The presence generation changes with every write that may remove pairs, and only with those")
    {
        WriteLedger ledger;
        auto generation = ledger.presenceGeneration();
        const auto changed = [&]
        {
            const auto now = ledger.presenceGeneration();
            const bool result = now != generation;
            generation = now;
            return result;
        };
        ledger.start(0);
        CHECK(changed());
        // A WorldState write of new pairs adds values and removes none.
        ledger.recordBreaks(1, g_kStructureBreaks);
        CHECK_FALSE(changed());
        // A recreation of values gives removed pairs their values again and removes none.
        for (const auto kind : { ForeignWriteKind::eExistingValues, ForeignWriteKind::eContinuedTransformJournal,
                                 ForeignWriteKind::eNoSceneInput, ForeignWriteKind::eRecreatedValues })
        {
            CAPTURE(static_cast<int>(kind));
            ledger.recordUntracked(1, false, kind);
            CHECK_FALSE(changed());
            ledger.recordUntracked(1, true, kind);
            CHECK(changed());
        }
        ledger.recordUntracked(1, false, ForeignWriteKind::eStructure);
        CHECK(changed());
        ledger.sealing(0, 1, SealedWrites::eWorldStateOnly);
        CHECK_FALSE(changed());
        ledger.recordAuthoring(1, 2, false);
        CHECK(changed());
        ledger.sealing(2, 3, SealedWrites::eUnknown);
        CHECK(changed());
        // Floors no writer recorded, found by a read or by a seal.
        ledger.observeFloor(5);
        CHECK(changed());
        ledger.sealing(5, 6, SealedWrites::eWorldStateOnly);
        CHECK_FALSE(changed());
        ledger.sealing(8, 9, SealedWrites::eWorldStateOnly);
        CHECK(changed());
        ledger.markUncertain();
        CHECK(changed());
        const auto previous = generation;
        CHECK(ledger.recordPresenceChange(10) == previous);
        CHECK(changed());
        CHECK(generation == previous + 1);
        CHECK(values(ledger.sealing(9, 10, SealedWrites::eWorldStateOnly).record) ==
              std::array<int64_t, 4>{ 10, 10, 10, 10 });
    }

    TEST_CASE("A pose break counts as structure after a change of presence it may follow")
    {
        SUBCASE("A write classified before a change and recorded after it")
        {
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 1, SealedWrites::eWorldStateOnly);
            const auto before = ledger.presenceGeneration();
            ledger.recordUntracked(2, false, ForeignWriteKind::eStructure);
            // Sealed first, so the change no longer makes every later value write structure.
            ledger.sealing(1, 2, SealedWrites::eWorldStateOnly);
            ledger.recordClassifiedBreaks(3, g_kPoseBreaks, before);
            ledger.recordClassifiedBreaks(4, g_kPoseBreaks, ledger.presenceGeneration());
            // A write of no scene input raises nothing, whatever its generation.
            ledger.recordClassifiedBreaks(5, WatermarkBreaks{}, before);
            CHECK(values(ledger.sealing(2, 5, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 5, 0, 4, 3 });
        }
        SUBCASE("A waiting write at or after a change, and not one before it")
        {
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 1, SealedWrites::eWorldStateOnly);
            const auto generation = ledger.presenceGeneration();
            ledger.recordClassifiedBreaks(3, g_kPoseBreaks, generation);
            ledger.recordClassifiedBreaks(5, g_kPoseBreaks, generation);
            ledger.recordUntracked(4, false, ForeignWriteKind::eStructure);
            CHECK(values(ledger.sealing(1, 3, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 3, 0, 3, 0 });
            CHECK(values(ledger.sealing(3, 5, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 5, 0, 5, 5 });
        }
        SUBCASE("A waiting write after a floor no writer recorded, found later")
        {
            for (const bool read : { false, true })
            {
                CAPTURE(read);
                WriteLedger ledger;
                ledger.start(0);
                ledger.sealing(0, 2, SealedWrites::eWorldStateOnly);
                // Classified before anything finds that another writer sealed ordinal 3.
                ledger.recordClassifiedBreaks(4, g_kPoseBreaks, ledger.presenceGeneration());
                if (read)
                {
                    ledger.observeFloor(3);
                }
                CHECK(values(ledger.sealing(3, 4, SealedWrites::eWorldStateOnly).record) ==
                      std::array<int64_t, 4>{ 4, 3, 4, 4 });
            }
        }
        SUBCASE("A waiting write when exclusive use begins")
        {
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 2, SealedWrites::eWorldStateOnly);
            ledger.recordClassifiedBreaks(5, g_kPoseBreaks, ledger.presenceGeneration());
            ledger.markUncertain();
            CHECK(values(ledger.sealing(2, 3, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 3, 3, 3, 3 });
            CHECK(values(ledger.sealing(3, 5, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 5, 3, 5, 5 });
        }
    }

    TEST_CASE("A pose break recorded after a waiting change of presence at or before it raises structure")
    {
        SUBCASE("A native value write the clone took, reported after the clone")
        {
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 1, SealedWrites::eWorldStateOnly);
            ledger.recordPresenceChange(2);
            ledger.recordUntracked(3, false, ForeignWriteKind::eExistingValues);
            // A write before the change is not affected.
            ledger.recordBreaks(2, g_kPoseBreaks);
            CHECK(values(ledger.sealing(1, 2, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 2, 0, 2, 2 });
            CHECK(values(ledger.sealing(2, 3, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 3, 0, 3, 3 });
            // Sealed, the change no longer makes value writes structure.
            ledger.recordUntracked(4, false, ForeignWriteKind::eExistingValues);
            ledger.recordClassifiedBreaks(4, g_kPoseBreaks, ledger.presenceGeneration());
            CHECK(values(ledger.sealing(3, 4, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 4, 0, 4, 3 });
        }
        SUBCASE("Breaks that raise no pose stay as they are")
        {
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 1, SealedWrites::eWorldStateOnly);
            ledger.recordPresenceChange(3);
            ledger.recordUntracked(4, false, ForeignWriteKind::eContinuedTransformJournal);
            ledger.recordBreaks(4, g_kStructureOnlyBreaks);
            ledger.recordBreaks(5, WatermarkBreaks{});
            CHECK(values(ledger.sealing(1, 5, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 5, 0, 3, 4 });
        }
        SUBCASE("A failed seal leaves the change waiting, and a floor another writer advanced covers it")
        {
            WriteLedger ledger;
            ledger.start(0);
            ledger.sealing(0, 1, SealedWrites::eWorldStateOnly);
            ledger.recordPresenceChange(2);
            ledger.sealFailed(ledger.sealing(1, 2, SealedWrites::eWorldStateOnly));
            ledger.recordUntracked(3, false, ForeignWriteKind::eExistingValues);
            CHECK(values(ledger.sealing(1, 3, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 3, 0, 3, 3 });
            ledger.recordPresenceChange(5);
            ledger.observeFloor(5);
            ledger.recordUntracked(6, false, ForeignWriteKind::eExistingValues);
            CHECK(values(ledger.sealing(5, 6, SealedWrites::eWorldStateOnly).record) ==
                  std::array<int64_t, 4>{ 6, 5, 6, 5 });
        }
    }

    TEST_CASE("A failed seal leaves its value breaks waiting, so a clone below it before the retry raises structure")
    {
        WriteLedger ledger;
        ledger.start(0);
        ledger.sealing(0, 3, SealedWrites::eWorldStateOnly);
        // A write of an existing value at 5, whose seal fails.
        ledger.recordBreaks(5, g_kPoseBreaks);
        ledger.sealFailed(ledger.sealing(3, 5, SealedWrites::eWorldStateOnly));
        // A clone at 4 may take the value written at 5.
        ledger.recordPresenceChange(4);
        CHECK(values(ledger.sealing(3, 4, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 4, 0, 4, 4 });
        CHECK(values(ledger.sealing(4, 5, SealedWrites::eWorldStateOnly).record) == std::array<int64_t, 4>{ 5, 0, 5, 5 });
    }

    TEST_CASE("A change of presence since an ordinal is found among sealed and waiting writes that may remove pairs")
    {
        WriteLedger ledger;
        ledger.start(0);
        CHECK(ledger.hasPresenceChangeSince(0));
        CHECK_FALSE(ledger.hasPresenceChangeSince(1));
        // A WorldState write of new pairs, existing values and a recreation of values add pairs and remove none.
        ledger.recordBreaks(2, g_kStructureBreaks);
        ledger.recordBreaks(3, g_kPoseBreaks);
        ledger.recordUntracked(3, false, ForeignWriteKind::eRecreatedValues);
        CHECK_FALSE(ledger.hasPresenceChangeSince(1));
        // A removal waiting for its seal, and once sealed.
        ledger.recordPresenceChange(4);
        CHECK(ledger.hasPresenceChangeSince(4));
        CHECK_FALSE(ledger.hasPresenceChangeSince(5));
        ledger.sealing(0, 5, SealedWrites::eWorldStateOnly);
        CHECK(ledger.hasPresenceChangeSince(4));
        CHECK_FALSE(ledger.hasPresenceChangeSince(5));
        ledger.recordUntracked(6, false, ForeignWriteKind::eExistingValues);
        CHECK_FALSE(ledger.hasPresenceChangeSince(5));
        // A recreation without range history may write anything.
        ledger.recordUntracked(7, true, ForeignWriteKind::eRecreatedValues);
        CHECK(ledger.hasPresenceChangeSince(7));
        ledger.recordUntracked(8, false, ForeignWriteKind::eStructure);
        CHECK(ledger.hasPresenceChangeSince(8));
        CHECK_FALSE(ledger.hasPresenceChangeSince(9));
        // Authoring, a seal of any writer and a native floor advance no writer recorded count at their newest ordinal.
        ledger.recordAuthoring(5, 9, false);
        CHECK(ledger.hasPresenceChangeSince(9));
        CHECK_FALSE(ledger.hasPresenceChangeSince(10));
        ledger.sealing(9, 11, SealedWrites::eUnknown);
        CHECK(ledger.hasPresenceChangeSince(11));
        CHECK_FALSE(ledger.hasPresenceChangeSince(12));
        ledger.observeFloor(13);
        CHECK(ledger.hasPresenceChangeSince(13));
        CHECK_FALSE(ledger.hasPresenceChangeSince(14));
        // The seal that takes an uncertainty counts as a change at its ordinal, not yet known before it, also when a
        // failed seal leaves the uncertainty waiting again.
        ledger.markUncertain();
        CHECK(ledger.hasPresenceChangeSince(100));
        ledger.sealFailed(ledger.sealing(13, 15, SealedWrites::eWorldStateOnly));
        CHECK(ledger.hasPresenceChangeSince(100));
        ledger.sealing(13, 15, SealedWrites::eWorldStateOnly);
        CHECK(ledger.hasPresenceChangeSince(15));
        CHECK_FALSE(ledger.hasPresenceChangeSince(16));
    }

    TEST_CASE("Records are sound and well formed against a brute-force model over seeded events")
    {
        // The model keeps every write that happened with the kinds of break it is, also writes the ledger is not told
        // of, which seals that may cover any writer, floors other writers advance and runs' starts may hide. A record
        // sealed at S certifies a read of (P, N], N <= S, when its breaks are at most P; no write of that kind may lie
        // there. It also counts the writes that may remove pairs, when they happen, so a WorldState write that took
        // its pairs as holding values when it last looked gives one its first value if such a write happened since.
        // A clone or removal at an ordinal not yet sealed may take values written at later ordinals, before or after
        // it, so a value write at or after it until it is sealed may give a pair its first value.
        enum Kind : int
        {
            eRange = 1,
            ePose = 2,
            eStructure = 4,
        };
        const auto kinds = [](WatermarkBreaks breaks)
        {
            if (breaks.range)
            {
                return eRange | ePose | eStructure;
            }
            return (breaks.pose ? ePose : 0) | (breaks.structure ? eStructure : 0);
        };
        const auto foreignKinds = [](bool withoutRangeHistory, ForeignWriteKind kind)
        {
            if (withoutRangeHistory)
            {
                return eRange | ePose | eStructure;
            }
            switch (kind)
            {
            case ForeignWriteKind::eStructure:
            case ForeignWriteKind::eRecreatedValues:
                return ePose | eStructure;
            case ForeignWriteKind::eExistingValues:
                return static_cast<int>(ePose);
            default:
                return 0;
            }
        };
        // Seed 98 seals over a value write, fails, and clones below it before the retry, where a reader sees it.
        for (const uint32_t seed : { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u, 11u, 12u, 98u })
        {
            CAPTURE(seed);
            std::mt19937 random(seed);
            const auto chance = [&](int percent) { return static_cast<int>(random() % 100) < percent; };
            WriteLedger ledger;
            const uint64_t start = random() % 3;
            ledger.start(start);
            // Every write that happened, by ordinal, with its kinds; the start counts as every kind.
            std::map<int64_t, int> truth{ { static_cast<int64_t>(start), eRange | ePose | eStructure } };
            uint64_t nativeFloor = start;
            std::array<int64_t, 4> last{ 0, 0, 0, 0 };
            // Writes that may remove pairs so far, and the presence generation and that count when a WorldState object
            // last saw its pairs holding values.
            int removals = 0;
            std::pair<uint64_t, int> looked{ ledger.presenceGeneration(), removals };
            // Ordinals of clones and removals, which count while the native floor is below them.
            std::set<int64_t> changes;
            // A value write at or after an unsealed clone or removal may give a pair its first value.
            const auto afterChange = [&](uint64_t ordinal, int kind)
            {
                const bool after = std::any_of(
                    changes.begin(), changes.end(),
                    [&](int64_t change)
                    { return change > static_cast<int64_t>(nativeFloor) && change <= static_cast<int64_t>(ordinal); });
                return after && (kind & ePose) != 0 ? kind | eStructure : kind;
            };
            // Ordinals of writes that may remove pairs, and whether the ledger knows of each yet: it learns of a write
            // it is told of at once, and of one it is not told of when a seal or a read accounts for its ordinal.
            std::map<int64_t, bool> removing;
            // A write by a WorldState object or a recreation of values adds pairs at most; any other may remove them.
            const auto happened = [&](uint64_t ordinal, int kind, bool addsOnly = false, bool told = true)
            {
                if (kind)
                {
                    truth[static_cast<int64_t>(ordinal)] |= kind;
                }
                if (!addsOnly && (kind & (eRange | eStructure)) != 0)
                {
                    ++removals;
                    auto& known = removing[static_cast<int64_t>(ordinal)];
                    known = known || told;
                }
            };
            // Every write that may remove pairs at or after an ordinal that the ledger knows of counts there.
            const auto checkPresence = [&](int64_t through)
            {
                for (auto& [ordinal, known] : removing)
                {
                    known = known || ordinal <= through;
                }
                for (int probe = 0; probe < 6; ++probe)
                {
                    const auto since = static_cast<int64_t>(random() % static_cast<uint64_t>(through + 3));
                    CAPTURE(since);
                    const bool removed = std::any_of(
                        removing.lower_bound(since), removing.end(), [](const auto& entry) { return entry.second; });
                    if (removed)
                    {
                        CHECK(ledger.hasPresenceChangeSince(static_cast<uint64_t>(since)));
                    }
                }
            };
            // A WorldState clone or removal, which may take values written at waiting later ordinals.
            const auto presenceChange = [&](uint64_t ordinal)
            {
                ledger.recordPresenceChange(ordinal);
                changes.insert(static_cast<int64_t>(ordinal));
                for (auto entry = truth.lower_bound(static_cast<int64_t>(ordinal)); entry != truth.end(); ++entry)
                {
                    entry->second |= (entry->second & ePose) != 0 ? eStructure : 0;
                }
                happened(ordinal, ePose | eStructure);
            };
            for (int event = 0; event < 300; ++event)
            {
                CAPTURE(event);
                const auto next = nativeFloor + 1;
                // Writes mostly take the next ordinal, and now and then a later one.
                const auto ahead = next + (chance(25) ? 1 + random() % 2 : 0);
                // A WorldState object looks at its pairs now and then.
                if (chance(30))
                {
                    looked = { ledger.presenceGeneration(), removals };
                }
                switch (random() % 11)
                {
                case 0:
                case 1:
                {
                    // WorldState writes of each class: pose only, new pairs or usd- names, non-scene names.
                    const WatermarkBreaks breaks = std::array<WatermarkBreaks, 3>{ g_kPoseBreaks, g_kStructureBreaks,
                                                                                   WatermarkBreaks{} }[random() % 3];
                    ledger.recordBreaks(ahead, breaks);
                    happened(ahead, afterChange(ahead, kinds(breaks)), true);
                    break;
                }
                case 6:
                {
                    // A WorldState write of pairs it took as holding values when it last looked.
                    ledger.recordClassifiedBreaks(ahead, g_kPoseBreaks, looked.first);
                    truth[static_cast<int64_t>(ahead)] |=
                        afterChange(ahead, removals != looked.second ? ePose | eStructure : ePose);
                    break;
                }
                case 2:
                {
                    const auto kind = static_cast<ForeignWriteKind>(random() % 5);
                    const bool withoutRangeHistory = chance(30);
                    ledger.recordUntracked(ahead, withoutRangeHistory, kind);
                    happened(ahead, afterChange(ahead, foreignKinds(withoutRangeHistory, kind)),
                             !withoutRangeHistory && kind == ForeignWriteKind::eRecreatedValues);
                    break;
                }
                case 3:
                {
                    // Authoring takes the next ordinal and seals it natively.
                    const bool withoutRangeHistory = chance(30);
                    ledger.recordAuthoring(nativeFloor, next, withoutRangeHistory);
                    happened(next, withoutRangeHistory ? eRange | ePose | eStructure : ePose | eStructure);
                    nativeFloor = next;
                    break;
                }
                case 4:
                {
                    // A writer the ledger is not told of seals natively, after writing anything; a read may see it.
                    const auto through = next + random() % 3;
                    happened(next + random() % (through - next + 1), static_cast<int>(random() % 8), false, false);
                    nativeFloor = through;
                    if (chance(50))
                    {
                        ledger.observeFloor(nativeFloor);
                        checkPresence(static_cast<int64_t>(nativeFloor));
                    }
                    break;
                }
                case 7:
                    presenceChange(ahead);
                    break;
                case 5:
                    // A run starts: anything may have been written before it, up to its first seal.
                    ledger.markUncertain();
                    // The ledger cannot place what it was not told of, but answers true until the next seal.
                    happened(next, static_cast<int>(random() % 8), false, false);
                    CHECK(ledger.hasPresenceChangeSince(next + random() % 4));
                    break;
                default:
                {
                    // A seal, of WorldState writes or of any writer, which may fail.
                    const auto ordinal = next + (chance(20) ? random() % 3 : 0);
                    const auto writes = chance(20) ? SealedWrites::eUnknown : SealedWrites::eWorldStateOnly;
                    if (writes == SealedWrites::eUnknown)
                    {
                        happened(next + random() % (ordinal - next + 1), static_cast<int>(random() % 8), false, false);
                    }
                    const auto seal = ledger.sealing(nativeFloor, ordinal, writes);
                    if (chance(15))
                    {
                        ledger.sealFailed(seal);
                        // A clone or removal below the failed seal's ordinal, before its retry, may take a value
                        // written at an ordinal that seal covered.
                        if (chance(50))
                        {
                            presenceChange(next + random() % (ordinal - next + 1));
                        }
                        break;
                    }
                    nativeFloor = ordinal;
                    checkPresence(static_cast<int64_t>(ordinal));
                    const auto& record = seal.record;
                    const auto sealed = static_cast<int64_t>(ordinal);
                    REQUIRE(record.sealed == sealed);
                    // Well formed, and never lower than the previous record.
                    CHECK(0 <= record.rangeBreak);
                    CHECK(record.rangeBreak <= std::min(record.poseBreak, record.structureBreak));
                    CHECK(record.poseBreak <= sealed);
                    CHECK(record.structureBreak <= sealed);
                    CHECK(record.rangeBreak >= last[1]);
                    CHECK(record.poseBreak >= last[2]);
                    CHECK(record.structureBreak >= last[3]);
                    last = values(record);
                    // Sound for readers at P < N <= S, record ordinals or not: ones whose last read was one of the
                    // latest ordinals, which recent writes may break, and random ones.
                    for (int reader = 0; reader < 14; ++reader)
                    {
                        const auto n =
                            reader < 6 ? sealed : 1 + static_cast<int64_t>(random() % static_cast<uint64_t>(sealed));
                        const auto p = reader < 6 ? std::max<int64_t>(0, sealed - 1 - reader) :
                                                    static_cast<int64_t>(random() % static_cast<uint64_t>(n));
                        CAPTURE(p);
                        CAPTURE(n);
                        const bool range = record.rangeBreak <= p && record.structureBreak <= p;
                        const bool pose = range && record.poseBreak <= p;
                        int within = 0;
                        for (auto entry = truth.upper_bound(p); entry != truth.end() && entry->first <= n; ++entry)
                        {
                            within |= entry->second;
                        }
                        if (range)
                        {
                            CHECK((within & (eRange | eStructure)) == 0);
                        }
                        if (pose)
                        {
                            CHECK((within & ePose) == 0);
                        }
                    }
                    break;
                }
                }
            }
        }
    }
}
