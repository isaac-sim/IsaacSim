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

#include "LocalExecutionFixtures.hpp"

#include <isaacsim/common/interfaces/Types.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace test;

namespace doctest
{
/** @brief Print recorded native output facts in failed assertions. */
template <>
struct StringMaker<std::optional<NativeOutputFacts>>
{
    static String convert(const std::optional<NativeOutputFacts>& facts)
    {
        if (!facts)
        {
            return "not recorded";
        }
        return String("{ ") + (facts->withoutRangeHistory ? "without history" : "with history") + ", kind " +
               toString(static_cast<int>(facts->kind)) + " }";
    }
};
} // namespace doctest

namespace
{

/** @brief The facts recorded for a native output, or no value if none were. */
std::optional<NativeOutputFacts> factsAt(const FakeStore& store, uint64_t ordinal)
{
    const auto facts = store.nativeFacts();
    const auto found = facts.find(ordinal);
    return found == facts.end() ? std::nullopt : std::optional<NativeOutputFacts>(found->second);
}

/** @brief Facts with the given range history flag and kind. */
std::optional<NativeOutputFacts> expect(bool withoutRangeHistory, ForeignWriteKind kind)
{
    return NativeOutputFacts{ withoutRangeHistory, kind };
}

/** @brief Compare facts by value. */
bool same(const std::optional<NativeOutputFacts>& left, const std::optional<NativeOutputFacts>& right)
{
    return left.has_value() == right.has_value() &&
           (!left || (left->withoutRangeHistory == right->withoutRangeHistory && left->kind == right->kind));
}

/** @brief The output ordinal of a participant's activation at a time on its timeline. */
uint64_t outputAt(const NativeCounter& counter, interfaces::Timestamp time)
{
    for (const auto& activation : counter.activations)
    {
        if (activation.time == time)
        {
            return activation.outputOrdinal;
        }
    }
    FAIL("No activation at " << time);
    return 0;
}

/**
 * @brief Report whether the native outputs recorded in [first, last] keep a pose-only reader's window certified: none
 * may have written without range history, values other than a continued journal, recreated values, or structure.
 */
bool certifiesPose(const FakeStore& store, uint64_t first, uint64_t last)
{
    const auto facts = store.nativeFacts();
    for (auto found = facts.lower_bound(first); found != facts.end() && found->first <= last; ++found)
    {
        const auto kind = found->second.kind;
        if (found->second.withoutRangeHistory || kind == ForeignWriteKind::eStructure ||
            kind == ForeignWriteKind::eExistingValues || kind == ForeignWriteKind::eRecreatedValues)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Report whether the native outputs recorded in [first, last] keep a range reader's window certified: none may
 * have written without range history.
 */
bool certifiesRange(const FakeStore& store, uint64_t first, uint64_t last)
{
    const auto facts = store.nativeFacts();
    for (auto found = facts.lower_bound(first); found != facts.end() && found->first <= last; ++found)
    {
        if (found->second.withoutRangeHistory)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Report, for each of a participant's activations, whether the native outputs recorded in its input window
 * keep it certified, as @p certifies tells it.
 */
std::vector<bool> certifiedWindows(const FakeStore& store,
                                   const NativeCounter& counter,
                                   bool (*certifies)(const FakeStore&, uint64_t, uint64_t))
{
    std::vector<bool> certified;
    for (const auto& activation : counter.activations)
    {
        certified.push_back(certifies(store, activation.inputStartOrdinal, activation.inputOrdinal));
    }
    return certified;
}

/**
 * @brief Run a task on its own thread, and abort the process if it does not finish in time.
 * @details A deadlocked thread can be neither joined nor left behind while the caller's state it uses goes away, so a
 * deadlock ends the test run instead of hanging it. The task's exception is rethrown once it has finished.
 * @param[in] task Task to run, which may use the caller's state.
 * @param[in] timeout Time it has to finish.
 */
void runOrAbort(std::function<void()> task, std::chrono::seconds timeout)
{
    struct Shared
    {
        std::mutex mutex;
        std::condition_variable finished;
        bool done = false;
        std::exception_ptr failure;
    };
    const auto shared = std::make_shared<Shared>();
    std::thread(
        [shared, task = std::move(task)]
        {
            std::exception_ptr failure;
            try
            {
                task();
            }
            catch (...)
            {
                failure = std::current_exception();
            }
            std::lock_guard<std::mutex> lock(shared->mutex);
            shared->failure = failure;
            shared->done = true;
            shared->finished.notify_all();
        })
        .detach();
    std::unique_lock<std::mutex> lock(shared->mutex);
    if (!shared->finished.wait_for(lock, timeout, [&] { return shared->done; }))
    {
        std::fprintf(
            stderr, "The task did not finish within %lld s; aborting\n", static_cast<long long>(timeout.count()));
        std::abort();
    }
    if (shared->failure)
    {
        std::rethrow_exception(shared->failure);
    }
}

} // namespace

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("Each native output is recorded with what its participant reports it wrote")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto subject = std::make_shared<NativeCounter>();
        subject->reports = { { 0, NativeOutputWrites::eNone },
                             { 10, NativeOutputWrites::eWorldStateOnly },
                             { 20, NativeOutputWrites::eStructure },
                             { 30, NativeOutputWrites::eExistingValues },
                             { 40, NativeOutputWrites::eContinuedTransformJournal },
                             { 50, NativeOutputWrites::eNone },
                             { 60, static_cast<NativeOutputWrites>(99) } };
        subject->unrecordedAt = 50;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("subject", subject, 1));
        runFor(*execution, 65);
        execution->stop();
        REQUIRE(execution->close(true));
        // Initialization may write anything, without range history.
        CHECK(same(factsAt(*store, subject->initializationOrdinals.second), expect(true, ForeignWriteKind::eStructure)));
        const std::map<interfaces::Timestamp, std::optional<NativeOutputFacts>> expected{
            { 0, expect(false, ForeignWriteKind::eNoSceneInput) },
            { 10, expect(false, ForeignWriteKind::eNoSceneInput) },
            { 20, expect(false, ForeignWriteKind::eStructure) },
            { 30, expect(false, ForeignWriteKind::eExistingValues) },
            // The first participant to continue its journal produces the run's journal.
            { 40, expect(false, ForeignWriteKind::eContinuedTransformJournal) },
            // Writes without range history may write anything, whatever the report.
            { 50, expect(true, ForeignWriteKind::eNoSceneInput) },
            // A report outside the enumeration may have written anything.
            { 60, expect(false, ForeignWriteKind::eStructure) },
        };
        for (const auto& [time, facts] : expected)
        {
            CAPTURE(time);
            CHECK(same(factsAt(*store, outputAt(*subject, time)), facts));
        }
    }

    TEST_CASE("A failed activation is recorded as one that may have written anything")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto subject = std::make_shared<NativeCounter>();
        subject->reports = { { 10, NativeOutputWrites::eNone } };
        subject->failsAt = 10;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("subject", subject, 1));
        REQUIRE(execution->startTo(15));
        REQUIRE_FALSE(execution->waitForTarget(15));
        CHECK(same(factsAt(*store, outputAt(*subject, 0)), expect(false, ForeignWriteKind::eExistingValues)));
        CHECK(same(factsAt(*store, outputAt(*subject, 10)), expect(true, ForeignWriteKind::eStructure)));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Only an activation without output, or a report of no native writes, records writing no scene input")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto subject = std::make_shared<NativeCounter>();
        // Outputs at 0, 40 and 80; the activations between them publish nothing.
        subject->returnsFalseAt = 40;
        subject->reports = { { 80, NativeOutputWrites::eNone }, { 10, NativeOutputWrites::eStructure } };
        REQUIRE(execution->create());
        REQUIRE(execution->attach("subject", subject, 1, false, {}, interfaces::RationalRate{ 25'000'000, 1 }));
        runFor(*execution, 85);
        execution->stop();
        REQUIRE(execution->close(true));
        REQUIRE_FALSE(subject->activations[1].publishesOutput);
        // The participant is not asked for a report when the activation publishes nothing.
        for (const interfaces::Timestamp time : { 10, 20, 30, 50, 60, 70 })
        {
            CAPTURE(time);
            CHECK(same(factsAt(*store, outputAt(*subject, time)), expect(false, ForeignWriteKind::eNoSceneInput)));
        }
        // An output that returns false may still have written; its report says what.
        CHECK(same(factsAt(*store, outputAt(*subject, 40)), expect(false, ForeignWriteKind::eExistingValues)));
        CHECK(same(factsAt(*store, outputAt(*subject, 80)), expect(false, ForeignWriteKind::eNoSceneInput)));
    }

    TEST_CASE("A participant that writes and returns false keeps a later continued journal from certifying poses")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto writer = std::make_shared<NativeCounter>();
        writer->returnsFalseAt = 10;
        auto producer = std::make_shared<NativeCounter>();
        producer->journaled = true;
        auto consumer = std::make_shared<NativeCounter>();
        consumer->reports = { { 0, NativeOutputWrites::eNone }, { 10, NativeOutputWrites::eNone } };
        bool certified = true;
        SUBCASE("A writer that returns false after writing values")
        {
            certified = false;
        }
        SUBCASE("A writer that reports writing nothing natively")
        {
            writer->reports = { { 10, NativeOutputWrites::eWorldStateOnly } };
        }
        REQUIRE(execution->create());
        REQUIRE(execution->attach("writer", writer, 1));
        REQUIRE(execution->attach("producer", producer, 2));
        REQUIRE(execution->attach("consumer", consumer, 3));
        runFor(*execution, 15);
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(same(factsAt(*store, outputAt(*producer, 10)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
        // The consumer's window at 10 holds the writer's output and then the producer's continued journal.
        const auto& window = consumer->activations.at(1);
        REQUIRE(window.time == 10);
        CHECK(window.inputStartOrdinal <= outputAt(*writer, 10));
        CHECK(window.inputOrdinal >= outputAt(*producer, 10));
        CHECK(certifiesPose(*store, window.inputStartOrdinal, window.inputOrdinal) == certified);
    }

    TEST_CASE("Only the first participant to continue its journal in a run produces the run's journal")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto first = std::make_shared<NativeCounter>();
        first->journaled = true;
        auto second = std::make_shared<NativeCounter>();
        second->journaled = true;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("first", first, 1));
        REQUIRE(execution->attach("second", second, 2));
        runFor(*execution, 25);
        execution->stop();
        REQUIRE(execution->close(true));
        for (const interfaces::Timestamp time : { 10, 20 })
        {
            CAPTURE(time);
            CHECK(same(
                factsAt(*store, outputAt(*first, time)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
            CHECK(same(factsAt(*store, outputAt(*second, time)), expect(false, ForeignWriteKind::eExistingValues)));
        }
    }

    TEST_CASE("Each run over a store elects its own journal producer")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        {
            auto execution = makeExecution(store, 5s, 5s);
            auto producer = std::make_shared<NativeCounter>();
            producer->journaled = true;
            REQUIRE(execution->create());
            REQUIRE(execution->attach("producer", producer, 1));
            runFor(*execution, 15);
            execution->stop();
            REQUIRE(execution->close(true));
            CHECK(same(
                factsAt(*store, outputAt(*producer, 10)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
        }
        // The next run over the store elects the first participant to continue its journal in that run, also over one
        // attached under the identity the previous run's producer had.
        auto execution = makeExecution(store, 5s, 5s);
        auto other = std::make_shared<NativeCounter>();
        other->journaled = true;
        auto renamed = std::make_shared<NativeCounter>();
        renamed->journaled = true;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("other", other, 1));
        REQUIRE(execution->attach("producer", renamed, 2));
        runFor(*execution, 15);
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(same(factsAt(*store, outputAt(*other, 10)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
        CHECK(same(factsAt(*store, outputAt(*renamed, 10)), expect(false, ForeignWriteKind::eExistingValues)));
    }

    TEST_CASE("An output written into a window that may have removed prims is recorded as recreating values")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        // An editor before the producer, which reports writing nothing except at the times the subcases say.
        auto editor = std::make_shared<NativeCounter>();
        editor->reports = { { 0, NativeOutputWrites::eNone },
                            { 10, NativeOutputWrites::eNone },
                            { 20, NativeOutputWrites::eNone },
                            { 30, NativeOutputWrites::eNone } };
        auto producer = std::make_shared<NativeCounter>();
        producer->journaled = true;
        // What the producer's output at 20 reports instead of a continued journal, and is recorded as.
        std::optional<NativeOutputWrites> reportAt20;
        ForeignWriteKind recordedAt20 = ForeignWriteKind::eRecreatedValues;
        // What the producer's output at 30 is recorded as.
        ForeignWriteKind recordedAt30 = ForeignWriteKind::eContinuedTransformJournal;
        // Native outputs recorded as structure count as changes that may remove, as a stage's ledger counts them; the
        // editor reports writing nothing in every other window, so only its output at 20 does.
        store->countsNativePresenceChanges = true;
        SUBCASE("A native output that may have changed structure")
        {
            editor->reports[20] = NativeOutputWrites::eStructure;
        }
        SUBCASE("A removal published through the store")
        {
            editor->onExecute = [&](const isaacsim::common::ovstage::NativeActivation& activation)
            {
                if (activation.time == 20)
                {
                    store->addPresenceChange(activation.outputOrdinal);
                }
            };
        }
        SUBCASE("An output that reports existing values")
        {
            editor->reports[20] = NativeOutputWrites::eStructure;
            reportAt20 = NativeOutputWrites::eExistingValues;
        }
        SUBCASE("An output that reports no native writes stays one")
        {
            editor->reports[20] = NativeOutputWrites::eStructure;
            reportAt20 = NativeOutputWrites::eNone;
            recordedAt20 = ForeignWriteKind::eNoSceneInput;
            // The next output that writes to existing prims is the one the change may make create prims again.
            recordedAt30 = ForeignWriteKind::eRecreatedValues;
        }
        if (reportAt20)
        {
            producer->reports[20] = *reportAt20;
        }
        REQUIRE(execution->create());
        REQUIRE(execution->attach("editor", editor, 1));
        REQUIRE(execution->attach("producer", producer, 2));
        runFor(*execution, 35);
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(same(factsAt(*store, outputAt(*producer, 10)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
        CHECK(same(factsAt(*store, outputAt(*producer, 20)), expect(false, recordedAt20)));
        // The change counts once, for the first output after it that writes to existing prims.
        CHECK(same(factsAt(*store, outputAt(*producer, 30)), expect(false, recordedAt30)));
    }

    TEST_CASE("Only the windows that hold a removal record recreated values, which later windows do not count")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        // Native outputs that may remove anything count as such, as a stage's ledger counts them: initializations, and
        // the editor's removal at 20. The editor otherwise reports writing nothing.
        store->countsNativePresenceChanges = true;
        auto execution = makeExecution(store, 5s, 5s);
        auto editor = std::make_shared<NativeCounter>();
        for (const interfaces::Timestamp time : { 0, 10, 20, 30, 40 })
        {
            editor->reports[time] = NativeOutputWrites::eNone;
        }
        editor->onExecute = [&](const isaacsim::common::ovstage::NativeActivation& activation)
        {
            if (activation.time == 20)
            {
                store->addPresenceChange(activation.outputOrdinal);
            }
        };
        // Two producers that write values of existing pairs: one reports existing values, one continues its journal.
        auto values = std::make_shared<NativeCounter>();
        auto journal = std::make_shared<NativeCounter>();
        journal->journaled = true;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("editor", editor, 1));
        REQUIRE(execution->attach("values", values, 2));
        REQUIRE(execution->attach("journal", journal, 3));
        runFor(*execution, 45);
        execution->stop();
        REQUIRE(execution->close(true));
        const auto recreated = expect(false, ForeignWriteKind::eRecreatedValues);
        const auto existing = expect(false, ForeignWriteKind::eExistingValues);
        const auto continued = expect(false, ForeignWriteKind::eContinuedTransformJournal);
        // The values producer's first window holds the journal producer's initialization, which may define anything;
        // the journal producer's first window holds only that recreation, which removes nothing.
        CHECK(same(factsAt(*store, outputAt(*values, 0)), recreated));
        CHECK(same(factsAt(*store, outputAt(*journal, 0)), continued));
        // Both windows that hold the removal at 20 record recreated values, and later windows values only again.
        const std::map<interfaces::Timestamp, std::pair<std::optional<NativeOutputFacts>, std::optional<NativeOutputFacts>>>
            expected{ { 10, { existing, continued } },
                      { 20, { recreated, recreated } },
                      { 30, { existing, continued } },
                      { 40, { existing, continued } } };
        for (const auto& [time, facts] : expected)
        {
            CAPTURE(time);
            CHECK(same(factsAt(*store, outputAt(*values, time)), facts.first));
            CHECK(same(factsAt(*store, outputAt(*journal, time)), facts.second));
        }
    }

    TEST_CASE("A removal while a participant publishes nothing counts for its next output")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        // An editor before the producer removes a prim at 20 and otherwise reports writing nothing.
        auto editor = std::make_shared<NativeCounter>();
        for (interfaces::Timestamp time = 0; time <= 80; time += 10)
        {
            editor->reports[time] = NativeOutputWrites::eNone;
        }
        editor->onExecute = [&](const isaacsim::common::ovstage::NativeActivation& activation)
        {
            if (activation.time == 20)
            {
                store->addPresenceChange(activation.outputOrdinal);
            }
        };
        // The producer publishes at 0, 40 and 80; the activations between publish nothing.
        auto producer = std::make_shared<NativeCounter>();
        producer->journaled = true;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("editor", editor, 1));
        REQUIRE(execution->attach("producer", producer, 2, false, {}, interfaces::RationalRate{ 25'000'000, 1 }));
        runFor(*execution, 85);
        execution->stop();
        REQUIRE(execution->close(true));
        uint64_t removal = outputAt(*editor, 20);
        const auto& publication = producer->activations.at(4);
        REQUIRE(publication.time == 40);
        REQUIRE(publication.publishesOutput);
        // The removal precedes the publication's own input window, which starts after the activation at 30.
        CHECK(publication.inputStartOrdinal > removal);
        CHECK(same(factsAt(*store, outputAt(*producer, 0)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
        CHECK(same(factsAt(*store, outputAt(*producer, 40)), expect(false, ForeignWriteKind::eRecreatedValues)));
        CHECK(same(factsAt(*store, outputAt(*producer, 80)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
    }

    TEST_CASE("A removal in the window of an output that reports no native writes counts for the next output")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto editor = std::make_shared<NativeCounter>();
        for (interfaces::Timestamp time = 0; time <= 40; time += 10)
        {
            editor->reports[time] = NativeOutputWrites::eNone;
        }
        editor->onExecute = [&](const isaacsim::common::ovstage::NativeActivation& activation)
        {
            if (activation.time == 20)
            {
                store->addPresenceChange(activation.outputOrdinal);
            }
        };
        // The producer's output at 20, whose window holds the removal, writes no scene input natively.
        auto producer = std::make_shared<NativeCounter>();
        producer->journaled = true;
        SUBCASE("An output that wrote nothing")
        {
            producer->reports[20] = NativeOutputWrites::eNone;
        }
        SUBCASE("An output that wrote only through WorldState")
        {
            producer->reports[20] = NativeOutputWrites::eWorldStateOnly;
        }
        REQUIRE(execution->create());
        REQUIRE(execution->attach("editor", editor, 1));
        REQUIRE(execution->attach("producer", producer, 2));
        runFor(*execution, 45);
        execution->stop();
        REQUIRE(execution->close(true));
        // The output at 30 starts its input window after the removal, but the output before it wrote no scene input.
        CHECK(producer->activations.at(3).inputStartOrdinal > outputAt(*editor, 20));
        CHECK(same(factsAt(*store, outputAt(*producer, 20)), expect(false, ForeignWriteKind::eNoSceneInput)));
        CHECK(same(factsAt(*store, outputAt(*producer, 30)), expect(false, ForeignWriteKind::eRecreatedValues)));
        CHECK(same(factsAt(*store, outputAt(*producer, 40)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
    }

    TEST_CASE("A participant's own output written without range history starts its next window anew")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        // Outputs without range history count as changes that may remove, as a stage's ledger counts them.
        store->countsNativePresenceChanges = true;
        auto execution = makeExecution(store, 5s, 5s);
        // The producer's output at 20 reports no native writes but wrote without range history, which the producer
        // knows of when it writes its next output, as it knows its own structure.
        auto producer = std::make_shared<NativeCounter>();
        producer->journaled = true;
        producer->reports[20] = NativeOutputWrites::eNone;
        producer->unrecordedAt = 20;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        runFor(*execution, 35);
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(same(factsAt(*store, outputAt(*producer, 20)), expect(true, ForeignWriteKind::eNoSceneInput)));
        CHECK(same(factsAt(*store, outputAt(*producer, 30)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
    }

    TEST_CASE("An output that continues its journal but returns false neither produces the journal nor certifies it")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        // The first participant publishes only at 0, where it reports a continued journal but returns false; the second
        // continues its journal and returns true at every time.
        auto first = std::make_shared<NativeCounter>();
        first->journaled = true;
        first->returnsFalseAt = 0;
        auto second = std::make_shared<NativeCounter>();
        second->journaled = true;
        auto consumer = std::make_shared<NativeCounter>();
        for (interfaces::Timestamp time = 0; time <= 20; time += 10)
        {
            consumer->reports[time] = NativeOutputWrites::eNone;
        }
        REQUIRE(execution->create());
        REQUIRE(execution->attach("first", first, 1, false, {}, interfaces::RationalRate{ 1, 1 }));
        REQUIRE(execution->attach("second", second, 2));
        REQUIRE(execution->attach("consumer", consumer, 3));
        runFor(*execution, 25);
        execution->stop();
        REQUIRE(execution->close(true));
        REQUIRE(first->activations.at(0).publishesOutput);
        REQUIRE_FALSE(first->activations.at(1).publishesOutput);
        CHECK(same(factsAt(*store, outputAt(*first, 0)), expect(false, ForeignWriteKind::eExistingValues)));
        // The second participant is the first to continue its journal in an output it returned true for.
        for (const interfaces::Timestamp time : { 0, 10, 20 })
        {
            CAPTURE(time);
            CHECK(same(
                factsAt(*store, outputAt(*second, time)), expect(false, ForeignWriteKind::eContinuedTransformJournal)));
        }
        // So its journal certifies the consumer's windows that hold only its outputs and the first participant's
        // activations that publish nothing; the first window also holds the first participant's output, which wrote
        // existing values.
        REQUIRE(consumer->activations.size() == 3);
        CHECK(certifiedWindows(*store, *consumer, certifiesPose) == std::vector<bool>{ false, true, true });
    }

    TEST_CASE("A native window certifies poses only while one participant's continued journal is its only native writer")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto producer = std::make_shared<NativeCounter>();
        producer->journaled = true;
        auto consumer = std::make_shared<NativeCounter>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        // Certification of the consumer's windows, at times 0, 10 and 20 unless a subcase says otherwise.
        std::vector<bool> expected;
        int64_t duration = 25;
        SUBCASE("only the producer writes")
        {
            REQUIRE(execution->attach("consumer", consumer, 3));
            expected = { true, true, true };
        }
        SUBCASE("a producer output that does not continue its journal breaks the window it lands in")
        {
            producer->breaksJournalAt = 10;
            REQUIRE(execution->attach("consumer", consumer, 3));
            expected = { true, false, true };
        }
        SUBCASE("a window holding several producer outputs breaks when any of them does not continue its journal")
        {
            consumer->period = 20;
            duration = 45;
            producer->breaksJournalAt = 10;
            REQUIRE(execution->attach("consumer", consumer, 3));
            // The consumer runs at 0, 20 and 40; its window at 20 holds the producer's outputs at 10 and 20.
            expected = { true, false, true };
        }
        SUBCASE("another native writer breaks every window")
        {
            REQUIRE(execution->attach("other", std::make_shared<NativeCounter>(), 2));
            REQUIRE(execution->attach("consumer", consumer, 3));
            expected = { false, false, false };
        }
        SUBCASE("a native writer after the consumer breaks every window, from its initialization on")
        {
            REQUIRE(execution->attach("consumer", consumer, 3));
            REQUIRE(execution->attach("other", std::make_shared<NativeCounter>(), 4));
            expected = { false, false, false };
        }
        SUBCASE("a second journal producer certifies no window")
        {
            auto second = std::make_shared<NativeCounter>();
            second->journaled = true;
            REQUIRE(execution->attach("second", second, 2));
            REQUIRE(execution->attach("consumer", consumer, 3));
            expected = { false, false, false };
        }
        runFor(*execution, duration);
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(certifiedWindows(*store, *consumer, certifiesPose) == expected);
    }

    TEST_CASE("A native window certifies its range history until an initialization or unrecorded output lands in it")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto producer = std::make_shared<NativeCounter>();
        auto consumer = std::make_shared<NativeCounter>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", producer, 1));
        // Certification of the consumer's windows, at times 0, 10 and 20 unless a subcase says otherwise.
        std::vector<bool> expected;
        int64_t duration = 25;
        SUBCASE("only recorded outputs")
        {
            REQUIRE(execution->attach("consumer", consumer, 3));
            expected = { true, true, true };
        }
        SUBCASE("an unrecorded output breaks the window it lands in")
        {
            producer->unrecordedAt = 10;
            REQUIRE(execution->attach("consumer", consumer, 3));
            expected = { true, false, true };
        }
        SUBCASE("a window holding several outputs breaks when any of them is unrecorded")
        {
            consumer->period = 20;
            duration = 45;
            producer->unrecordedAt = 10;
            REQUIRE(execution->attach("consumer", consumer, 3));
            // The consumer runs at 0, 20 and 40; its window at 20 holds the producer's outputs at 10 and 20.
            expected = { true, false, true };
        }
        SUBCASE("a native initialization after the consumer's breaks only its first window")
        {
            REQUIRE(execution->attach("consumer", consumer, 3));
            REQUIRE(execution->attach("other", std::make_shared<NativeCounter>(), 4));
            expected = { false, true, true };
        }
        runFor(*execution, duration);
        execution->stop();
        REQUIRE(execution->close(true));
        CHECK(certifiedWindows(*store, *consumer, certifiesRange) == expected);
    }

    TEST_CASE("Every endpoint gets its own nonzero serial, and a native participant is never attached again in a run")
    {
        // A run's journal producer is the endpoint whose serial it holds. A native participant cannot be removed, and
        // no native participant is attached during a run, so the serials of one run are those of its startup endpoints;
        // across executions a new endpoint of the same identity has a new serial.
        const Endpoint first;
        const Endpoint second;
        CHECK(first.serial != 0);
        CHECK(second.serial != 0);
        CHECK(first.serial != second.serial);
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", std::make_shared<NativeCounter>(), 1));
        runFor(*execution, 15);
        CHECK(errorCode(execution->removeParticipant("producer")) == interfaces::StatusCode::eNotSupported);
        // Neither under its identity nor under another one is a native participant attached while a run goes on.
        CHECK(errorCode(execution->attach("producer", std::make_shared<NativeCounter>(), 2)) ==
              interfaces::StatusCode::eNotSupported);
        CHECK(errorCode(execution->attach("late", std::make_shared<NativeCounter>(), 3)) ==
              interfaces::StatusCode::eNotSupported);
        execution->stop();
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Native outputs are described without the host's lock while other participants are admitted")
    {
        // A worker that held the host's lock while it asked the store would deadlock in the query's own call, which
        // takes that lock, and two native participants and an application participant keep admissions going.
        runOrAbort(
            []
            {
                auto store = std::make_shared<FakeStore>();
                store->setNative(true);
                auto execution = makeExecution(store, 30s, 30s);
                std::weak_ptr<LocalExecution> weak = execution;
                std::atomic<size_t> queries{ 0 };
                store->onPresenceQuery = [&](uint64_t)
                {
                    if (const auto locked = weak.lock())
                    {
                        static_cast<void>(locked->inspectTiming());
                    }
                    ++queries;
                };
                auto first = std::make_shared<NativeCounter>();
                first->journaled = true;
                auto second = std::make_shared<NativeCounter>();
                second->journaled = true;
                second->period = 7;
                REQUIRE(execution->create());
                REQUIRE(execution->attach("first", first, 1));
                REQUIRE(execution->attach("recorder", std::make_shared<Recorder>("/recorder", 3), 2));
                REQUIRE(execution->attach("second", second, 3));
                runFor(*execution, 2000);
                execution->stop();
                REQUIRE(execution->close(true));
                store->onPresenceQuery = nullptr;
                CHECK(queries.load() >= first->activations.size() + second->activations.size() - 2);
                CHECK(first->activations.size() >= 200);
            },
            std::chrono::seconds(120));
    }
}
