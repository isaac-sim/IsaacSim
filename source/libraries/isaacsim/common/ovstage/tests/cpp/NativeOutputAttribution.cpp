// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/details/NativeOutputAttribution.hpp>

#include <cstddef>
#include <cstdint>
#include <ostream> // IWYU pragma: keep
#include <random>
#include <set>
#include <string>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;
using isaacsim::common::ovstage::ForeignWriteKind;
using isaacsim::common::ovstage::NativeActivation;
using isaacsim::common::ovstage::NativeOutputWrites;
using isaacsim::common::ovstage::details::NativeOutputAttribution;
using isaacsim::common::ovstage::details::NativeOutputFacts;

namespace doctest
{
template <>
struct StringMaker<NativeOutputFacts>
{
    static String convert(const NativeOutputFacts& facts)
    {
        return (std::string(facts.withoutRangeHistory ? "{without range history, " : "{with range history, ") +
                std::to_string(static_cast<int>(facts.kind)) + "}")
            .c_str();
    }
};
} // namespace doctest

namespace isaacsim::common::ovstage::details
{
/** @brief Facts compare equal when they say the same, so doctest can compare and print them. */
inline bool operator==(const NativeOutputFacts& left, const NativeOutputFacts& right)
{
    return left.withoutRangeHistory == right.withoutRangeHistory && left.kind == right.kind;
}
} // namespace isaacsim::common::ovstage::details

namespace
{

/** @brief A participant whose reports the test sets, which counts how often each is asked. */
class Reporting final : public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization&) override
    {
        return {};
    }

    interfaces::Result<bool> executeNative(const NativeActivation&) override
    {
        return true;
    }

    NativeOutputWrites lastOutputWrites() const noexcept override
    {
        ++reportQueries;
        return report;
    }

    bool lastOutputWroteWithoutRangeHistory() const noexcept override
    {
        ++historyQueries;
        return unrecorded;
    }

    NativeOutputWrites report = NativeOutputWrites::eExistingValues;
    bool unrecorded = false;
    mutable int reportQueries = 0;
    mutable int historyQueries = 0;
};

/** @brief An activation that reads (start, input] and writes at input + 1. */
NativeActivation activationAt(uint64_t start, uint64_t input, bool publishes = true)
{
    NativeActivation activation;
    activation.inputStartOrdinal = start;
    activation.inputOrdinal = input;
    activation.outputOrdinal = input + 1;
    activation.publishesOutput = publishes;
    return activation;
}

/** @brief The callbacks of one attributeOutput() call, which record how they were called. */
struct Calls
{
    bool elected = true;
    bool presenceChanged = false;
    int elections = 0;
    std::vector<uint64_t> presenceQueries;

    NativeOutputFacts attribute(NativeOutputAttribution& attribution,
                                const NativeActivation& activation,
                                const Reporting& participant,
                                bool returnedTrue)
    {
        return attribution.attributeOutput(
            activation, participant, returnedTrue,
            [this]
            {
                ++elections;
                return elected;
            },
            [this](uint64_t ordinal)
            {
                presenceQueries.push_back(ordinal);
                return presenceChanged;
            });
    }
};

/** @brief One step of a participant's run, for the differential test. */
struct Step
{
    /** @brief The activation failed; nothing else applies. */
    bool fails = false;
    bool publishes = true;
    NativeOutputWrites report = NativeOutputWrites::eExistingValues;
    bool unrecorded = false;
    bool returnedTrue = true;
    bool elected = true;
};

/**
 * @brief Reference of the facts of step @p index of @p steps, which activates at input start 10 * index + 1: from the
 * whole history, not from incremental state.
 */
NativeOutputFacts reference(const std::vector<Step>& steps, size_t index, const std::set<uint64_t>& removals)
{
    const auto& step = steps[index];
    if (step.fails)
    {
        return {};
    }
    if (!step.publishes)
    {
        return { false, ForeignWriteKind::eNoSceneInput };
    }
    switch (step.report)
    {
    case NativeOutputWrites::eNone:
    case NativeOutputWrites::eWorldStateOnly:
        return { step.unrecorded, ForeignWriteKind::eNoSceneInput };
    case NativeOutputWrites::eStructure:
        return { step.unrecorded, ForeignWriteKind::eStructure };
    default:
        break;
    }
    const bool continued =
        step.report == NativeOutputWrites::eContinuedTransformJournal && step.returnedTrue && step.elected;
    // The window starts at the first activation after the newest earlier step that may have written scene input.
    size_t first = 0;
    for (size_t earlier = 0; earlier < index; ++earlier)
    {
        const auto facts = reference(steps, earlier, removals);
        if (facts.kind != ForeignWriteKind::eNoSceneInput || facts.withoutRangeHistory)
        {
            first = earlier + 1;
        }
    }
    const uint64_t start = 10 * first + 1;
    const bool removed = removals.lower_bound(start) != removals.end();
    ForeignWriteKind kind = continued ? ForeignWriteKind::eContinuedTransformJournal : ForeignWriteKind::eExistingValues;
    if (removed)
    {
        kind = ForeignWriteKind::eRecreatedValues;
    }
    return { step.unrecorded, kind };
}

} // namespace

TEST_SUITE("isaacsim.common.ovstage")
{
    TEST_CASE("A host attributes each output of a native participant from its reports")
    {
        Reporting participant;
        Calls calls;
        NativeOutputAttribution attribution;
        const auto activation = activationAt(1, 1);
        struct Case
        {
            NativeOutputWrites report;
            bool returnedTrue;
            bool elected;
            NativeOutputFacts facts;
            int elections;
        };
        const std::vector<Case> cases{
            { NativeOutputWrites::eExistingValues, true, true, { false, ForeignWriteKind::eExistingValues }, 0 },
            { NativeOutputWrites::eStructure, true, true, { false, ForeignWriteKind::eStructure }, 0 },
            { NativeOutputWrites::eNone, true, true, { false, ForeignWriteKind::eNoSceneInput }, 0 },
            { NativeOutputWrites::eWorldStateOnly, false, true, { false, ForeignWriteKind::eNoSceneInput }, 0 },
            // Only the journal producer's continued journal, returned true for, raises nothing.
            { NativeOutputWrites::eContinuedTransformJournal,
              true,
              true,
              { false, ForeignWriteKind::eContinuedTransformJournal },
              1 },
            { NativeOutputWrites::eContinuedTransformJournal, true, false, { false, ForeignWriteKind::eExistingValues }, 1 },
            { NativeOutputWrites::eContinuedTransformJournal, false, true, { false, ForeignWriteKind::eExistingValues }, 0 },
            // A report outside the enumeration may have written anything.
            { static_cast<NativeOutputWrites>(99), true, true, { false, ForeignWriteKind::eStructure }, 0 },
        };
        for (const auto& item : cases)
        {
            CAPTURE(static_cast<int>(item.report));
            CAPTURE(item.returnedTrue);
            CAPTURE(item.elected);
            for (const bool unrecorded : { false, true })
            {
                CAPTURE(unrecorded);
                participant.report = item.report;
                participant.unrecorded = unrecorded;
                calls.elected = item.elected;
                calls.elections = 0;
                const auto attributed = calls.attribute(attribution, activation, participant, item.returnedTrue);
                // Range history is the participant's own report, whatever it wrote.
                CHECK_EQ(attributed, NativeOutputFacts{ unrecorded, item.facts.kind });
                CHECK_EQ(calls.elections, item.elections);
            }
        }
        CHECK_EQ(participant.reportQueries, static_cast<int>(2 * cases.size()));
        CHECK_EQ(participant.historyQueries, static_cast<int>(2 * cases.size()));
    }

    TEST_CASE("A host attributes initialization, failures and activations that publish nothing without asking")
    {
        Reporting participant;
        participant.report = NativeOutputWrites::eStructure;
        participant.unrecorded = true;
        Calls calls;
        NativeOutputAttribution attribution;
        CHECK_EQ(attribution.attributeUnknownOutput(), NativeOutputFacts{ true, ForeignWriteKind::eStructure });
        const auto skipped = calls.attribute(attribution, activationAt(1, 1, false), participant, false);
        CHECK_EQ(skipped, NativeOutputFacts{ false, ForeignWriteKind::eNoSceneInput });
        CHECK_EQ(participant.reportQueries, 0);
        CHECK_EQ(participant.historyQueries, 0);
        CHECK(calls.presenceQueries.empty());
    }

    TEST_CASE("An output that writes to existing prims after a removal in its presence window may recreate them")
    {
        Reporting participant;
        Calls calls;
        NativeOutputAttribution attribution;
        calls.presenceChanged = true;
        // Values and a continued journal may recreate a removed prim, which a continued journal still continues.
        participant.report = NativeOutputWrites::eExistingValues;
        auto attributed = calls.attribute(attribution, activationAt(1, 1), participant, true);
        CHECK_EQ(attributed, NativeOutputFacts{ false, ForeignWriteKind::eRecreatedValues });
        participant.report = NativeOutputWrites::eContinuedTransformJournal;
        attributed = calls.attribute(attribution, activationAt(3, 3), participant, true);
        CHECK_EQ(attributed, NativeOutputFacts{ false, ForeignWriteKind::eRecreatedValues });
        // The journal's producer is still elected, so another participant's continued journal does not produce it.
        CHECK_EQ(calls.elections, 1);
        CHECK_EQ(calls.presenceQueries, std::vector<uint64_t>{ 1, 3 });
        // Structure needs no downgrade, and outputs that wrote no scene input are not asked about.
        calls.presenceQueries.clear();
        for (const auto report :
             { NativeOutputWrites::eStructure, NativeOutputWrites::eNone, NativeOutputWrites::eWorldStateOnly })
        {
            participant.report = report;
            attributed = calls.attribute(attribution, activationAt(5, 5), participant, true);
            CHECK_NE(attributed.kind, ForeignWriteKind::eRecreatedValues);
        }
        CHECK(calls.presenceQueries.empty());
    }

    TEST_CASE("The presence window starts after the participant's newest output that may have written scene input")
    {
        Reporting participant;
        Calls calls;
        NativeOutputAttribution attribution;
        const auto windowOf = [&](const NativeActivation& activation)
        {
            calls.presenceQueries.clear();
            participant.report = NativeOutputWrites::eExistingValues;
            participant.unrecorded = false;
            calls.attribute(attribution, activation, participant, true);
            REQUIRE_EQ(calls.presenceQueries.size(), 1u);
            return calls.presenceQueries.front();
        };
        // The first activation opens the window at its own input start.
        CHECK_EQ(windowOf(activationAt(1, 1)), 1u);
        CHECK_EQ(windowOf(activationAt(3, 3)), 3u);
        // Activations that publish nothing, or write no scene input natively, keep it open.
        calls.attribute(attribution, activationAt(5, 5, false), participant, false);
        participant.report = NativeOutputWrites::eNone;
        calls.attribute(attribution, activationAt(7, 7), participant, true);
        participant.report = NativeOutputWrites::eWorldStateOnly;
        calls.attribute(attribution, activationAt(9, 9), participant, false);
        CHECK_EQ(windowOf(activationAt(11, 11)), 5u);
        // An output without range history, also one that wrote no scene input, ends it, as structure does.
        participant.report = NativeOutputWrites::eNone;
        participant.unrecorded = true;
        calls.attribute(attribution, activationAt(13, 13), participant, true);
        CHECK_EQ(windowOf(activationAt(15, 15)), 15u);
        participant.report = NativeOutputWrites::eStructure;
        calls.attribute(attribution, activationAt(17, 17), participant, true);
        CHECK_EQ(windowOf(activationAt(19, 19)), 19u);
        // So does a failed activation, which may have written anything.
        participant.report = NativeOutputWrites::eNone;
        calls.attribute(attribution, activationAt(21, 21), participant, true);
        attribution.attributeUnknownOutput();
        CHECK_EQ(windowOf(activationAt(23, 23)), 23u);
        // A recreating output wrote scene input, so the next window starts after it.
        calls.presenceChanged = true;
        CHECK_EQ(windowOf(activationAt(25, 25)), 25u);
        CHECK_EQ(windowOf(activationAt(27, 27)), 27u);
    }

    TEST_CASE("Attribution over random runs matches a reference computed from each run's whole history")
    {
        std::mt19937 random(20261129);
        const std::vector<NativeOutputWrites> reports{ NativeOutputWrites::eExistingValues,
                                                       NativeOutputWrites::eStructure, NativeOutputWrites::eNone,
                                                       NativeOutputWrites::eWorldStateOnly,
                                                       NativeOutputWrites::eContinuedTransformJournal };
        for (int run = 0; run < 500; ++run)
        {
            CAPTURE(run);
            const size_t count = 1 + random() % 12;
            std::vector<Step> steps(count);
            for (auto& step : steps)
            {
                step.fails = random() % 8 == 0;
                step.publishes = random() % 4 != 0;
                step.report = reports[random() % reports.size()];
                step.unrecorded = random() % 5 == 0;
                step.returnedTrue = random() % 3 != 0;
                step.elected = random() % 4 != 0;
            }
            // Removals at random ordinals of the run, each activation reading (10k, 10k + 9] and writing above it.
            std::set<uint64_t> removals;
            for (size_t index = random() % 4; index > 0; --index)
            {
                removals.insert(1 + random() % (10 * count));
            }
            NativeOutputAttribution attribution;
            Reporting participant;
            for (size_t index = 0; index < count; ++index)
            {
                CAPTURE(index);
                const auto& step = steps[index];
                const uint64_t start = 10 * index + 1;
                NativeOutputFacts attributed;
                if (step.fails)
                {
                    attributed = attribution.attributeUnknownOutput();
                }
                else
                {
                    participant.report = step.report;
                    participant.unrecorded = step.unrecorded;
                    attributed = attribution.attributeOutput(
                        activationAt(start, start + 8, step.publishes), participant, step.returnedTrue,
                        [&] { return step.elected; },
                        [&](uint64_t ordinal) { return removals.lower_bound(ordinal) != removals.end(); });
                }
                const auto expected = reference(steps, index, removals);
                CHECK_EQ(attributed, expected);
            }
        }
    }
}
