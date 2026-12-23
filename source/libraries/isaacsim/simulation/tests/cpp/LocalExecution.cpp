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
#include "isaacsim/common/interfaces/IData.hpp"
#include "isaacsim/common/interfaces/IParticipant.hpp"
#include "isaacsim/common/interfaces/ISimulationView.hpp"
#include "isaacsim/common/interfaces/Query.hpp"
#include "isaacsim/common/interfaces/Types.hpp"
#include "isaacsim/common/interfaces/details/IExecution.hpp"
#include "isaacsim/common/interfaces/details/IParticipantWorker.hpp"

#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace test;
namespace ovstage = isaacsim::usd::ovstage;

namespace
{

/** @brief Thrown by probingHook() instead of a wait on a probing thread. */
struct WouldWait
{
};

/** @brief Set on a thread while ownerReadWaits() probes on it. */
thread_local bool g_probing = false;

/** @brief Blocking-wait hook that refuses a probing thread's wait, which would wait for the thread itself. */
void probingHook(void* state, void (*wait)(void* state))
{
    if (g_probing)
    {
        throw WouldWait{};
    }
    wait(state);
}

/**
 * @brief Report whether an owner lease taken on the calling thread passes the native-call check and then has to wait
 * for a publication in progress. Requires probingHook() installed.
 */
bool ownerReadWaits(LocalExecution& execution)
{
    g_probing = true;
    bool waited = false;
    try
    {
        static_cast<void>(execution.acquireOwner());
    }
    catch (const WouldWait&)
    {
        waited = true;
    }
    g_probing = false;
    return waited;
}

} // namespace

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("Absolute stepping initializes lazily while timing inspection leaves configuration open")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        const auto timing = execution->inspectTiming();
        CHECK(timing.state == interfaces::SimulationState::ePaused);
        CHECK(timing.currentTime == 0);
        CHECK(counter->stageId == 0);
        CHECK(counter->activations.empty());
        CHECK(errorCode(execution->startTo(0)) == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(execution->attach("observer", std::make_shared<Recorder>("/observer"), 2, true, {}));
        CHECK_FALSE(store->isExclusive());
        REQUIRE(execution->startTo(15));
        REQUIRE(execution->waitForTarget(15));
        CHECK(counter->stageId == 42);
        REQUIRE(counter->activations.size() == 2);
        CHECK(counter->activations.front().time == 0);
        CHECK(first(readSealed(*execution, *store, "/counter", "count")) == 10.0f);
        REQUIRE(execution->attach("late", false, 3, {}));
        REQUIRE(execution->removeParticipant("late"));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Every native output is recorded before the seal that covers it, which seals only store writes")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        counter->unrecordedAt = 10;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        REQUIRE(execution->startTo(15));
        REQUIRE(execution->waitForTarget(15));
        REQUIRE(counter->activations.size() == 2);
        // Each native output, the initialization's without range history and the one at 10 as reported, is recorded
        // just before the seal at its ordinal, and no seal covers an output recorded after it.
        std::vector<std::string> natives;
        std::vector<uint64_t> sealed;
        for (const auto& event : store->sealEvents())
        {
            if (event.rfind("native ", 0) == 0)
            {
                natives.push_back(event);
                const auto ordinal = std::stoull(event.substr(7));
                CHECK(std::none_of(sealed.begin(), sealed.end(), [&](uint64_t seal) { return seal >= ordinal; }));
            }
            else
            {
                sealed.push_back(std::stoull(event.substr(5)));
            }
        }
        REQUIRE(natives.size() == 3);
        CHECK(natives[0].find("without history") != std::string::npos);
        CHECK(natives[1].find("without history") == std::string::npos);
        CHECK(natives[2].find("without history") != std::string::npos);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A native call's mark ends, then its output is recorded and sealed, before its exclusive use ends")
    {
        for (const bool initializationFails : { false, true })
        {
            CAPTURE(initializationFails);
            auto store = std::make_shared<FakeStore>();
            store->setNative(true);
            auto execution = makeExecution(store, 5s, 5s);
            auto counter = std::make_shared<NativeCounter>();
            counter->failsInitialization = initializationFails;
            // The native output a participant's worker recorded last, which its own seal covers.
            thread_local std::optional<uint64_t> s_recorded;
            std::vector<std::string> probed;
            // Declared after what the callback uses, so a failed check closes the execution, joining the workers that
            // call it, before those go away; it also removes the hook for the tests that follow.
            struct Teardown
            {
                LocalExecution& execution;
                FakeStore& store;
                ~Teardown()
                {
                    static_cast<void>(execution.close(true));
                    store.onSealEvent = nullptr;
                    ovstage::exchangeBlockingWaitHook(&probingHook, nullptr);
                }
            } teardown{ *execution, *store };
            REQUIRE(ovstage::exchangeBlockingWaitHook(nullptr, &probingHook));
            store->onSealEvent = [&](const std::string& event)
            {
                const auto ordinal = std::stoull(event.substr(event.find(' ') + 1));
                const bool native = event.rfind("native ", 0) == 0;
                // Other seals are the dispatcher's.
                if (!native && s_recorded != ordinal)
                {
                    return;
                }
                s_recorded = native ? std::optional<uint64_t>(ordinal) : std::nullopt;
                // The participant's call has ended, so an owner call on its thread is no longer refused, while the
                // call's exclusive use still holds off reads under an owner lease.
                CHECK_FALSE(ovstage::findActivationOf(execution.get()));
                CHECK(ownerReadWaits(*execution));
                probed.push_back(event.substr(0, event.find(' ')));
            };
            REQUIRE(execution->create());
            REQUIRE(execution->attach("counter", counter, 1));
            REQUIRE(execution->startTo(15));
            const auto outcome = execution->waitForTarget(15);
            // Initialization's output and two activations' are recorded and sealed; a failed initialization's output is
            // recorded only.
            if (initializationFails)
            {
                CHECK_FALSE(outcome);
                CHECK(probed == std::vector<std::string>{ "native" });
            }
            else
            {
                CHECK(outcome);
                CHECK(probed == std::vector<std::string>{ "native", "seal", "native", "seal", "native", "seal" });
            }
            REQUIRE(execution->close(true));
        }
    }

    TEST_CASE("A native activation that fails after writing has its output recorded without range history, unsealed")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        counter->failsAt = 10;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        REQUIRE(execution->startTo(15));
        const auto outcome = execution->waitForTarget(15);
        REQUIRE_FALSE(outcome);
        CHECK(outcome.getError().message.find("failed after writing") != std::string::npos);
        REQUIRE(counter->activations.size() == 2);
        // The failed output, which may have written anything, is recorded before exclusive use ends; no seal covers it.
        const auto failed = counter->activations.back().outputOrdinal;
        const auto events = store->sealEvents();
        CHECK(std::find(events.begin(), events.end(), "native " + std::to_string(failed) + " without history") !=
              events.end());
        CHECK(std::none_of(events.begin(), events.end(),
                           [&](const std::string& event)
                           { return event.rfind("seal ", 0) == 0 && std::stoull(event.substr(5)) >= failed; }));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Named stage populations are sealed in position order before initialization ordinals are planned")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto later = std::make_shared<NativeCounter>();
        later->population = "second";
        auto earlier = std::make_shared<NativeCounter>();
        earlier->population = "first";
        auto unnamed = std::make_shared<NativeCounter>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("later", later, 3));
        REQUIRE(execution->attach("unnamed", unnamed, 2));
        REQUIRE(execution->attach("earlier", earlier, 1));
        CHECK(store->populations.empty());
        REQUIRE(execution->startTo(15));
        REQUIRE(execution->waitForTarget(15));

        // The store starts sealed at 7; each population seals one more ordinal before the floor is planned from.
        using Applied = std::vector<std::pair<std::string, uint64_t>>;
        CHECK(store->populations == Applied{ { "first", 7 }, { "second", 8 } });
        CHECK(earlier->initializationOrdinals == std::pair<uint64_t, uint64_t>{ 9, 10 });
        // Every participant reads the sealed populations at its input ordinal.
        for (const auto& counter : { earlier, unnamed, later })
        {
            REQUIRE(counter->populatedAtInput);
            CHECK(*counter->populatedAtInput == 2.0f);
        }
        // A later start applies nothing again.
        REQUIRE(execution->startTo(25));
        REQUIRE(execution->waitForTarget(25));
        CHECK(store->populations.size() == 2);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A failed stage population fails the start, attributed to its participant, without exclusive use")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        store->populationFailure = interfaces::Status{ interfaces::StatusCode::eNotFound, "nothing registered", {} };
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        counter->population = "missing";
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        const auto started = execution->startTo(15);
        REQUIRE_FALSE(started);
        CHECK(started.getError().code == interfaces::StatusCode::eNotFound);
        CHECK(std::get<std::string>(started.getError().details.at("participant")) == "counter");
        CHECK_FALSE(store->isExclusive());
        CHECK(counter->stageId == 0);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A start rejected while planning applies no stage population")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        // The pipeline's ordinals cannot be represented above this floor.
        REQUIRE(store->advanceWriteFloor(static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) - 1));
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        counter->population = "engine";
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        CHECK(errorCode(execution->startTo(15)) == interfaces::StatusCode::eInvalidArgument);
        CHECK(store->populations.empty());
        CHECK_FALSE(store->isExclusive());
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A participant attached without naming a population is started as before")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        REQUIRE(execution->startTo(15));
        REQUIRE(execution->waitForTarget(15));
        CHECK(store->populations.empty());
        // Initialization continues from the store's own floor.
        CHECK(counter->initializationOrdinals == std::pair<uint64_t, uint64_t>{ 7, 8 });
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A store without a native stage applies no population")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<NativeCounter>();
        counter->population = "unused";
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        REQUIRE(execution->startTo(15));
        REQUIRE(execution->waitForTarget(15));
        CHECK(store->populations.empty());
        CHECK(counter->fallbackCalls > 0);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Absolute stepping retains a lazy initialization failure")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto participant = std::make_shared<FailingStart>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("broken", participant, 1));
        REQUIRE(execution->startTo(10));
        const auto outcome = execution->waitForTarget(10);
        REQUIRE_FALSE(outcome);
        CHECK(outcome.getError().code == interfaces::StatusCode::eInternalError);
        CHECK(std::get<std::string>(outcome.getError().details.at("participant")) == "broken");
        const auto repeated = execution->startTo(20);
        REQUIRE_FALSE(repeated);
        CHECK(repeated.getError().message == outcome.getError().message);
        CHECK(execution->inspectTiming().failure->message == outcome.getError().message);
        REQUIRE(execution->close(true));
        CHECK(participant->closeCalls == 1);
    }

    TEST_CASE("An input batch at a time before the first start is queued, and published together at that time")
    {
        auto store = std::make_shared<BatchStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", std::make_shared<Counter>(), 1));
        const interfaces::Query paths(std::string("/scene"));
        REQUIRE(execution->writeInputBatch({ { paths, "size", scalar(8) }, { paths, "extent", scalar(4) } }, 5));
        REQUIRE(execution->startTo(4));
        REQUIRE(execution->waitForTarget(4));
        CHECK(errorCode(readSealed(*execution, *store, "/scene", "size")) == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        CHECK(first(readSealed(*execution, *store, "/scene", "size", 5)) == 8.0f);
        CHECK(first(readSealed(*execution, *store, "/scene", "extent", 5)) == 4.0f);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A failed owner input batch is never sealed")
    {
        auto store = std::make_shared<FailingBatchStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", std::make_shared<Counter>(), 1));
        const interfaces::Query paths("/scene");
        const std::vector<interfaces::AttributeWrite> writes{ { paths, "size", scalar(8) },
                                                              { paths, "extent", scalar(4) } };
        REQUIRE(execution->writeInputBatch(writes, std::nullopt));
        REQUIRE(execution->startTo(10));
        const auto outcome = execution->waitForTarget(10);
        REQUIRE_FALSE(outcome);
        CHECK_EQ(outcome.getError().code, interfaces::StatusCode::eInternalError);
        CHECK_EQ(outcome.getError().message, "Batch storage failed");
        CHECK_UNARY(outcome.getError().details.count("mutation_started") == 1);
        const auto partiallyWritten = store->partialOrdinal.load();
        REQUIRE_GT(partiallyWritten, 0);
        const auto floor = store->getWriteFloor();
        REQUIRE(floor);
        CHECK_LT(floor.getValue(), partiallyWritten);
        CHECK_FALSE(store->read(paths, "size", floor.getValue()));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Timing inspection and input admission agree when ordinal space is exhausted")
    {
        auto store = std::make_shared<FakeStore>();
        // One initialization ordinal and three pipeline positions, the last the control participant's, leave exactly
        // one nanosecond to run.
        const auto maximum = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
        REQUIRE(store->advanceWriteFloor(maximum - 8));
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("idle", std::make_shared<Recorder>("/counter"), 1, true, {}));
        CHECK(execution->inspectTiming().nextInputTime == 0);
        REQUIRE(execution->writeInput(std::string("/input"), "value", scalar(7.0f), std::nullopt));
        REQUIRE(execution->startTo(1));
        // N = max(position) + 2: positions 0 and 1, and the control participant's slot last, which no local participant
        // takes.
        CHECK_EQ(store->getTimeMapping()->roleCount, 3);
        REQUIRE(execution->waitForTarget(1));
        CHECK(first(readSealed(*execution, *store, "/input", "value")) == 7.0f);
        CHECK(store->getWriteFloor().getValue() == maximum);
        const auto timing = execution->inspectTiming();
        CHECK(timing.state == interfaces::SimulationState::ePaused);
        CHECK(timing.currentTime == 1);
        CHECK_FALSE(timing.nextInputTime);
        for (const auto time : { std::optional<interfaces::Timestamp>{}, std::optional<interfaces::Timestamp>(2) })
        {
            const auto result = execution->writeInput(std::string("/input"), "value", scalar(8.0f), time);
            REQUIRE_FALSE(result);
            CHECK(result.getError().code == interfaces::StatusCode::eOutOfRange);
        }
        CHECK(execution->getCurrentTime() == 1);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("An absolute run waits for lazy initialization and responds to stop or timeout")
    {
        class Initializer final : public interfaces::IViewParticipant
        {
        public:
            std::promise<void> entered;
            std::promise<void> released;
            int executions = 0;
            interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
            {
                entered.set_value();
                // Bounded, so a test that fails before releasing it reports instead of hanging.
                released.get_future().wait_for(10s);
                return {};
            }
            interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
            {
                return interfaces::Timestamp(0);
            }
            interfaces::Result<bool> execute(const interfaces::ParticipantActivation&) override
            {
                ++executions;
                return false;
            }
            interfaces::Result<void> close() override
            {
                return {};
            }
        };
        auto execution = makeExecution(std::make_shared<FakeStore>(), 1s, 5s);
        auto participant = std::make_shared<Initializer>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("initializer", participant, 1));
        auto initialized = std::async(std::launch::async,
                                      [&]
                                      {
                                          auto started = execution->startTo(10);
                                          return started ? execution->waitForTarget(10) : started;
                                      });
        REQUIRE(participant->entered.get_future().wait_for(5s) == std::future_status::ready);
        CHECK(initialized.wait_for(0ms) == std::future_status::timeout);
        CHECK(errorCode(execution->startTo(10)) == interfaces::StatusCode::ePreconditionFailed);
        SUBCASE("Stop during initialization")
        {
            execution->stop();
            const auto result = initialized.get();
            CHECK(result);
            participant->released.set_value();
        }
        SUBCASE("Initialization timeout")
        {
            // Release the initializer before asserting, so a missed timeout fails instead of hanging.
            const auto timedOut = initialized.wait_for(5s);
            participant->released.set_value();
            REQUIRE(timedOut == std::future_status::ready);
            const auto result = initialized.get();
            CHECK_FALSE(result);
            CHECK(errorCode(result) == interfaces::StatusCode::eTimeout);
        }
        REQUIRE(execution->close(true));
        CHECK(participant->executions == 0);
    }

    TEST_CASE("Absolute control rejects competing runs and cancellation only removes the completion")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto gate = std::make_shared<Gate>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("gate", gate, 1));
        CHECK(errorCode(execution->startTo(0)) == interfaces::StatusCode::eInvalidArgument);
        CHECK(errorCode(execution->stepToAsync(20, {})) == interfaces::StatusCode::eInvalidArgument);
        std::atomic<int> callbacks{ 0 };
        std::promise<interfaces::Result<void>> completed;
        auto future = completed.get_future();
        auto wait = execution->stepToAsync(20,
                                           [&](interfaces::Result<void> result)
                                           {
                                               ++callbacks;
                                               completed.set_value(std::move(result));
                                           });
        REQUIRE(wait);
        REQUIRE(gate->entered.get_future().wait_for(5s) == std::future_status::ready);
        const auto timing = execution->inspectTiming();
        CHECK(timing.state == interfaces::SimulationState::eRunning);
        CHECK(timing.activeTarget == 20);
        CHECK(timing.currentTime < 20);
        CHECK(errorCode(execution->startTo(20)) == interfaces::StatusCode::ePreconditionFailed);
        CHECK(errorCode(execution->startTo(30)) == interfaces::StatusCode::ePreconditionFailed);
        SUBCASE("Cancellation preserves the admitted target")
        {
            wait.getValue()->cancel();
            gate->released.set_value();
            REQUIRE(execution->waitForTarget(20));
            CHECK(callbacks == 0);
            CHECK(execution->getCurrentTime() == 20);
            REQUIRE(execution->startTo(30));
            REQUIRE(execution->waitForTarget(30));
        }
        SUBCASE("Normal completion")
        {
            gate->released.set_value();
            REQUIRE(future.wait_for(5s) == std::future_status::ready);
            REQUIRE(future.get());
            CHECK(callbacks == 1);
            CHECK(execution->inspectTiming().currentTime == 20);
        }
        SUBCASE("Normal stop completes the registered wait")
        {
            execution->stop();
            REQUIRE(future.wait_for(5s) == std::future_status::ready);
            REQUIRE(future.get());
            CHECK(execution->getCurrentTime() < 20);
            gate->released.set_value();
        }
        SUBCASE("Failure is delivered to the registered wait")
        {
            execution->fail({ interfaces::StatusCode::eInternalError, "control failure" });
            REQUIRE(future.wait_for(5s) == std::future_status::ready);
            auto result = future.get();
            REQUIRE_FALSE(result);
            CHECK(result.getError().message == "control failure");
            gate->released.set_value();
        }
        REQUIRE(execution->close(true));
    }

    TEST_CASE("An asynchronous completion can release the last owner reference")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto gate = std::make_shared<Gate>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("gate", gate, 1));
        std::promise<bool> finished;
        auto completed = finished.get_future();
        auto registration =
            execution->stepToAsync(20,
                                   [retained = execution, &finished](interfaces::Result<void> result) mutable
                                   {
                                       retained.reset();
                                       finished.set_value(result.hasValue());
                                   });
        REQUIRE(registration);
        REQUIRE(gate->entered.get_future().wait_for(5s) == std::future_status::ready);
        execution.reset();
        gate->released.set_value();
        REQUIRE(completed.wait_for(5s) == std::future_status::ready);
        CHECK(completed.get());
        registration.getValue()->cancel();
    }

    TEST_CASE("Destroying the owner preserves failure delivered to an outstanding control wait")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto gate = std::make_shared<Gate>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("gate", gate, 1));
        std::promise<interfaces::Result<void>> finished;
        auto completed = finished.get_future();
        auto registration = execution->stepToAsync(
            20, [&finished](interfaces::Result<void> result) { finished.set_value(std::move(result)); });
        REQUIRE(registration);
        REQUIRE(gate->entered.get_future().wait_for(5s) == std::future_status::ready);
        execution->fail({ interfaces::StatusCode::eInternalError, "preserved failure" });
        gate->released.set_value();
        execution.reset();
        REQUIRE(completed.wait_for(5s) == std::future_status::ready);
        const auto result = completed.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().message == "preserved failure");
    }

    TEST_CASE("Destroying the owner during a run completes an outstanding control wait as a normal stop")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto gate = std::make_shared<Gate>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("gate", gate, 1));
        std::promise<interfaces::Result<void>> finished;
        auto completed = finished.get_future();
        auto registration = execution->stepToAsync(
            20, [&finished](interfaces::Result<void> result) { finished.set_value(std::move(result)); });
        REQUIRE(registration);
        REQUIRE(gate->entered.get_future().wait_for(5s) == std::future_status::ready);
        // Destruction stops the run, then joins the worker held in the gate. While the gate holds the activation at
        // 10, the target cannot be reached, so only that stop can complete the wait.
        auto destroyed = std::async(std::launch::async, [&execution] { execution.reset(); });
        // Assert only after releasing the gate: a failed assertion would otherwise block in the future's destructor.
        const auto stopped = completed.wait_for(5s);
        gate->released.set_value();
        destroyed.get();
        REQUIRE(stopped == std::future_status::ready);
        CHECK(completed.get());
        // The run stopped before the activation at 20, so success reports a normal stop, not the target.
        REQUIRE(gate->activations.size() == 2);
        CHECK(gate->activations.back().time == 10);
    }

    TEST_CASE("Destroying the owner in one completion preserves another queued completion")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        auto gate = std::make_shared<Gate>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("gate", gate, 1));
        std::promise<void> entered;
        std::promise<void> released;
        auto release = released.get_future();
        auto first =
            execution->stepToAsync(20,
                                   [retained = execution, &entered, &release](interfaces::Result<void> result) mutable
                                   {
                                       CHECK(result);
                                       entered.set_value();
                                       release.wait_for(10s);
                                       retained.reset();
                                   });
        REQUIRE(first);
        REQUIRE(gate->entered.get_future().wait_for(5s) == std::future_status::ready);
        gate->released.set_value();
        REQUIRE(entered.get_future().wait_for(5s) == std::future_status::ready);
        std::promise<interfaces::Result<void>> completed;
        auto outcome = completed.get_future();
        auto second =
            execution->stepToAsync(30, [&](interfaces::Result<void> result) { completed.set_value(std::move(result)); });
        REQUIRE(second);
        REQUIRE(execution->waitForTarget(30));
        // A subsequent failure must not replace the outcome of a target already reached.
        execution->fail({ interfaces::StatusCode::eInternalError, "later failure" });
        execution.reset();
        released.set_value();
        REQUIRE(outcome.wait_for(5s) == std::future_status::ready);
        CHECK(outcome.get());
        first.getValue()->cancel();
        second.getValue()->cancel();
    }

    TEST_CASE("A reactive consumer reads its producer's output at the same time")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        REQUIRE(execution->attach("consumer", true, 2, { "producer" }));
        auto producer = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "producer", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        auto consumer = execution->bindEndpoint(interfaces::SimulationViewContext{ "consumer" });
        REQUIRE(producer);
        REQUIRE(consumer);
        auto& produced = *producer.getValue();
        auto& consumed = *consumer.getValue();

        auto producing = std::async(std::launch::async,
                                    [&]
                                    {
                                        for (interfaces::Timestamp time = 0;; time += 10)
                                        {
                                            auto active = execution->step(produced, time, std::nullopt);
                                            if (!active || !active.getValue())
                                            {
                                                return;
                                            }
                                            CHECK(execution
                                                      ->write(produced, std::string("/sensor"), "value",
                                                              scalar(static_cast<float>(time)), std::nullopt)
                                                      .hasValue());
                                        }
                                    });
        auto consuming =
            std::async(std::launch::async,
                       [&]
                       {
                           std::vector<std::pair<interfaces::Timestamp, float>> seen;
                           for (;;)
                           {
                               auto active = execution->step(consumed, std::nullopt, std::nullopt);
                               if (!active || !active.getValue())
                               {
                                   return seen;
                               }
                               auto value = execution->read(consumed, std::string("/sensor"), "value", std::nullopt);
                               seen.emplace_back(consumed.time.load(), first(value));
                           }
                       });
        auto started = execution->start(interfaces::Duration(25));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        CHECK(execution->getCurrentTime() == 25);
        CHECK(store->isExclusive());
        CHECK(first(readSealed(*execution, *store, "/sensor", "value")) == 20.0f);
        execution->stop();
        producing.get();
        CHECK(consuming.get() ==
              std::vector<std::pair<interfaces::Timestamp, float>>{ { 0, 0.0f }, { 10, 10.0f }, { 20, 20.0f } });
    }

    TEST_CASE("Published outputs keep the declared type of the values written")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto producer = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "producer", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(producer);
        auto& produced = *producer.getValue();
        auto producing = std::async(
            std::launch::async,
            [&]
            {
                for (interfaces::Timestamp time = 0;; time += 10)
                {
                    auto active = execution->step(produced, time, std::nullopt);
                    if (!active || !active.getValue())
                    {
                        return;
                    }
                    // The owned copy of numeric values must keep the writer's type.
                    auto values = scalar(1.0f);
                    values.setTypeName("timecode");
                    CHECK(execution->write(produced, std::string("/sensor"), "value", values, std::nullopt).hasValue());
                }
            });
        auto started = execution->start(interfaces::Duration(15));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        producing.get();
        REQUIRE(store->getWriteCount() > 0);
        CHECK(store->getTypeName("value") == std::optional<std::string>("timecode"));
    }

    TEST_CASE("An activation does not see its own staged writes and cannot repeat a column")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("worker", false, 1, {}));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "worker", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        auto& worker = *bound.getValue();
        // Outside-in input before the first start is published at time zero.
        auto predicateInput = execution->writeInput(interfaces::Query(), "x", scalar(1.0f), std::nullopt);
        REQUIRE_FALSE(predicateInput);
        CHECK(predicateInput.getError().code == interfaces::StatusCode::eNotSupported);
        REQUIRE(execution->writeInput(std::string("/state"), "x", scalar(1.0f), std::nullopt));

        auto running = std::async(
            std::launch::async,
            [&]
            {
                REQUIRE(execution->step(worker, 0, std::nullopt).getValue());
                CHECK(first(execution->read(worker, std::string("/state"), "x", std::nullopt)) == 1.0f);
                // The owner already wrote x at time zero, so this time's x is taken.
                auto predicateWrite = execution->write(worker, interfaces::Query(), "x", scalar(2.0f), std::nullopt);
                REQUIRE_FALSE(predicateWrite);
                CHECK(predicateWrite.getError().code == interfaces::StatusCode::eNotSupported);
                auto taken = execution->write(worker, std::string("/state"), "x", scalar(2.0f), std::nullopt);
                REQUIRE_FALSE(taken.hasValue());
                CHECK(taken.getError().code == interfaces::StatusCode::eWriteConflict);
                REQUIRE(execution->write(worker, std::string("/state"), "y", scalar(2.0f), std::nullopt));
                auto own = execution->read(worker, std::string("/state"), "y", std::nullopt);
                REQUIRE_FALSE(own.hasValue());
                CHECK(own.getError().code == interfaces::StatusCode::eInvalidArgument);
                auto repeated = execution->write(worker, std::string("/state"), "y", scalar(3.0f), std::nullopt);
                REQUIRE_FALSE(repeated.hasValue());
                CHECK(repeated.getError().code == interfaces::StatusCode::eWriteConflict);
                auto later = execution->write(worker, std::string("/state"), "y", scalar(3.0f), 5);
                REQUIRE_FALSE(later.hasValue());
                CHECK(later.getError().code == interfaces::StatusCode::eNotSupported);
                auto future = execution->read(worker, std::string("/state"), "x", interfaces::Timestamp(0));
                REQUIRE_FALSE(future.hasValue());
                CHECK(future.getError().code == interfaces::StatusCode::eOutOfRange);
                REQUIRE(execution->step(worker, 10, std::nullopt).getValue());
                CHECK(first(execution->read(worker, std::string("/state"), "y", std::nullopt)) == 2.0f);
                return execution->step(worker, 20, std::nullopt);
            });
        auto started = execution->start(interfaces::Duration(15));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        auto last = running.get();
        REQUIRE(last.hasValue());
        CHECK_FALSE(last.getValue());
        auto stale = execution->writeInput(std::string("/state"), "x", scalar(4.0f), std::nullopt);
        CHECK_FALSE(stale.hasValue());
    }

    TEST_CASE("Native initialization output precedes time zero and handles expire with the host")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto counter = std::make_shared<Counter>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("counter", counter, 1));
        REQUIRE(execution->attach("reader", false, 2, {}));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "reader", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        auto& reader = *bound.getValue();
        auto reading = std::async(
            std::launch::async,
            [&]
            {
                std::vector<float> seen;
                for (interfaces::Timestamp time = 0;; time += 10)
                {
                    auto active = execution->step(reader, time, std::nullopt);
                    if (!active || !active.getValue())
                    {
                        return seen;
                    }
                    seen.push_back(first(execution->read(reader, std::string("/counter"), "count", std::nullopt)));
                }
            });
        auto started = execution->start(interfaces::Duration(15));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        // The counter at position 1 publishes before the reader at position 2 at the same time.
        CHECK(reading.get() == std::vector<float>{ 0.0f, 10.0f });
        REQUIRE(execution->close(true));
        auto data = counter->getData();
        execution.reset();
        auto expired = data->read(std::string("/counter"), "count");
        REQUIRE_FALSE(expired.hasValue());
        CHECK(expired.getError().code == interfaces::StatusCode::ePreconditionFailed);
    }

    TEST_CASE("Reads and writes require an active activation")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("idle", false, 1, {}));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "idle", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        auto& idle = *bound.getValue();
        CHECK(execution->read(idle, std::string("/a"), "x", std::nullopt).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(execution->write(idle, std::string("/a"), "x", scalar(1.0f), std::nullopt).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(store->getWriteCount() == 0);
    }

    TEST_CASE("A native participant writes the OVStage store directly at its ordinals")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto counter = std::make_shared<NativeCounter>();
        // Native output triggers the reactive reader at 0 and 10, which sees it at the same time.
        CHECK(runCounter(store, counter) == std::vector<float>{ 0.0f, 10.0f });
        CHECK(counter->fallbackCalls == 0);
        CHECK(counter->stageId == 42);
        CHECK_FALSE(counter->initializedReactively);
        // The fake store starts at floor 7: initialization reads 7 and writes the reserved ordinal 8.
        CHECK(counter->initializationOrdinals == std::pair<uint64_t, uint64_t>{ 7, 8 });
        REQUIRE(counter->activations.size() == 2);
        const auto& zero = counter->activations[0];
        CHECK_FALSE(zero.triggered);
        CHECK(zero.time == 0);
        CHECK(zero.inputStartOrdinal == 9);
        CHECK(zero.outputOrdinal == zero.inputOrdinal + 1);
        const auto& ten = counter->activations[1];
        CHECK_FALSE(ten.triggered);
        CHECK(ten.time == 10);
        CHECK(ten.elapsed.count() == 10);
        CHECK(ten.inputStartOrdinal == zero.outputOrdinal + 1);
        CHECK(ten.outputOrdinal == ten.inputOrdinal + 1);
    }

    TEST_CASE("A native participant uses its view when the store is not an OVStage stage")
    {
        auto store = std::make_shared<FakeStore>();
        auto counter = std::make_shared<NativeCounter>();
        CHECK(runCounter(store, counter) == std::vector<float>{ 0.0f, 10.0f });
        // Closing ends exclusive use, so the store can be authored again.
        CHECK_FALSE(store->isExclusive());
        CHECK(counter->activations.empty());
        CHECK(counter->fallbackCalls == 3);
    }

    TEST_CASE("Rejected starts leave the store untouched")
    {
        auto store = std::make_shared<BatchStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->attach("worker", false, 1, {}).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(execution->start(std::nullopt).getError().code == interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("worker", false, 1, {}));
        REQUIRE(execution->bindEndpoint(
            interfaces::SimulationViewContext{ "worker", isaacsim::common::interfaces::RationalRate{ 100, 1 } }));
        CHECK(execution->start(interfaces::Duration(0)).getError().code == interfaces::StatusCode::eInvalidArgument);
        // The target is representable as a time but not as an ordinal.
        constexpr auto huge = std::numeric_limits<int64_t>::max() / 2;
        CHECK(execution->start(interfaces::Duration(huge)).getError().code == interfaces::StatusCode::eInvalidArgument);
        // Input staged before the first start, alone or as a batch, is checked once ordinals exist.
        SUBCASE("a write")
        {
            REQUIRE(execution->writeInput(std::string("/state"), "x", scalar(1.0f), huge));
        }
        SUBCASE("a batch")
        {
            REQUIRE(execution->writeInputBatch({ { interfaces::Query(std::string("/state")), "x", scalar(1.0f) } }, huge));
        }
        CHECK(execution->start(std::nullopt).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK_FALSE(store->isExclusive());
        CHECK(execution->getState() == interfaces::SimulationState::ePaused);
    }

    TEST_CASE("Owner reads during a run see every publication sealed")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bindEndpoint(interfaces::SimulationViewContext{
            "producer", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto producing = produce(*execution, *bound.getValue(), 1);
        auto started = execution->start(interfaces::Duration(2000));
        REQUIRE(started);
        size_t reads = 0;
        while (execution->getCurrentTime() < *started.getValue() && !execution->getTerminalOutcome())
        {
            auto value = readSealed(*execution, *store, "/sensor", "value");
            // Before the first publication there is no value yet; a retained value is never newer than the floor.
            if (!value)
            {
                REQUIRE(value.getError().code == interfaces::StatusCode::eInvalidArgument);
            }
            ++reads;
        }
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        producing.get();
        CHECK(reads > 0);
        CHECK(first(readSealed(*execution, *store, "/sensor", "value")) == 2000.0f);
    }

    TEST_CASE("A host not owned through a LocalExecution pointer refuses to be created")
    {
        // Owned through its interface, the host has no weak_from_this() for views and participant data to use.
        std::shared_ptr<interfaces::details::IExecution> execution(
            static_cast<interfaces::details::IExecution*>(new LocalExecution(std::make_shared<FakeStore>(), 1s, 1s)));
        auto created = execution->create();
        REQUIRE_FALSE(created);
        CHECK(created.getError().code == interfaces::StatusCode::ePreconditionFailed);
    }

    TEST_CASE("Owner reads and input address explicit times")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "producer", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        CHECK(readSealed(*execution, *store, "/sensor", "value", interfaces::Timestamp(0)).getError().code ==
              interfaces::StatusCode::eOutOfRange);
        auto producing = produce(*execution, *bound.getValue(), 10);
        auto started = execution->start(interfaces::Duration(25));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        CHECK(first(readSealed(*execution, *store, "/sensor", "value", interfaces::Timestamp(20))) == 20.0f);
        // A later time is not sealed; an earlier one is no longer retained.
        CHECK(readSealed(*execution, *store, "/sensor", "value", interfaces::Timestamp(30)).getError().code ==
              interfaces::StatusCode::eOutOfRange);
        CHECK(readSealed(*execution, *store, "/sensor", "value", interfaces::Timestamp(10)).getError().code ==
              interfaces::StatusCode::eOutOfRange);
        CHECK(execution->writeInput(std::string("/input"), "x", scalar(1.0f), interfaces::Timestamp(5)).getError().code ==
              interfaces::StatusCode::eOutOfRange);
        REQUIRE(execution->writeInput(std::string("/input"), "x", scalar(2.0f), interfaces::Timestamp(40)));
        auto resumed = execution->start(interfaces::Duration(20));
        REQUIRE(resumed);
        REQUIRE(execution->waitForTarget(*resumed.getValue()));
        CHECK(first(readSealed(*execution, *store, "/input", "x")) == 2.0f);
        // A later start checks its target against the existing ordinals.
        CHECK(execution->start(interfaces::Duration(std::numeric_limits<int64_t>::max() / 2)).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        execution->stop();
        producing.get();
    }

    TEST_CASE("A failed initialization fails the run and is still closed")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto failing = std::make_shared<FailingStart>();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("failing", failing, 1));
        auto later = std::make_shared<Counter>();
        REQUIRE(execution->attach("later", later, 2));
        auto started = execution->start(interfaces::Duration(10));
        REQUIRE(started);
        auto finished = execution->waitForTarget(*started.getValue());
        REQUIRE_FALSE(finished.hasValue());
        CHECK(std::get<std::string>(finished.getError().details.at("participant")) == "failing");
        CHECK(execution->getState() == interfaces::SimulationState::eFailed);
        REQUIRE(execution->close(true));
        CHECK(failing->closeCalls == 1);
        CHECK_FALSE(static_cast<bool>(later->getData()));
    }

    TEST_CASE("Scoped participant state is released before unregistering its worker")
    {
        class ScopedParticipant final : public interfaces::IViewParticipant,
                                        public isaacsim::common::interfaces::details::IParticipantWorker
        {
        public:
            LocalExecution* host = nullptr;
            bool failInitialization = false;
            bool failContext = false;
            bool entered = false;
            bool released = false;
            bool closeCalled = false;

            void runWorker(const std::function<void()>& run) override
            {
                CHECK(host->isOnHostWorker());
                entered = true;
                struct Release
                {
                    ScopedParticipant& participant;
                    ~Release()
                    {
                        participant.released = true;
                        const bool registered = participant.host->isOnHostWorker();
                        CHECK(registered);
                        if (registered)
                        {
                            auto result = participant.host->close(true);
                            CHECK_FALSE(result);
                            if (!result)
                            {
                                CHECK(result.getError().code == interfaces::StatusCode::ePreconditionFailed);
                            }
                        }
                    }
                } release{ *this };
                if (failContext)
                {
                    throw std::runtime_error("worker context failed");
                }
                run();
            }
            interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
            {
                CHECK(entered);
                CHECK_FALSE(released);
                if (failInitialization)
                {
                    throw std::runtime_error("initialization failed");
                }
                return {};
            }
            interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
            {
                CHECK(entered);
                CHECK_FALSE(released);
                return m_next;
            }
            interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
            {
                CHECK(entered);
                CHECK_FALSE(released);
                m_next = activation.time + 10;
                return false;
            }
            interfaces::Result<void> close() override
            {
                CHECK(released);
                CHECK_FALSE(host->isOnHostWorker());
                closeCalled = true;
                return {};
            }

        private:
            interfaces::Timestamp m_next = 0;
        };
        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        auto participant = std::make_shared<ScopedParticipant>();
        participant->host = execution.get();
        SUBCASE("normal exit")
        {
        }
        SUBCASE("failed initialization")
        {
            participant->failInitialization = true;
        }
        SUBCASE("failed worker context")
        {
            participant->failContext = true;
        }
        REQUIRE(execution->create());
        REQUIRE(execution->attach("scoped", participant, 1));
        auto started = execution->start(interfaces::Duration(21));
        REQUIRE(started);
        auto result = execution->waitForTarget(*started.getValue());
        const bool failed = participant->failInitialization || participant->failContext;
        CHECK(result.hasValue() != failed);
        if (failed)
        {
            REQUIRE_FALSE(result);
            CHECK(result.getError().code == interfaces::StatusCode::eInternalError);
            CHECK(std::get<std::string>(result.getError().details.at("participant")) == "scoped");
        }
        REQUIRE(execution->close(true));
        CHECK(participant->entered);
        CHECK(participant->released);
        CHECK(participant->closeCalled != participant->failContext);
    }

    TEST_CASE("Terminal transitions wake suspended and reactive application waiters")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("first", false, 1, {}));
        REQUIRE(execution->attach("second", false, 2, {}));
        REQUIRE(execution->attach("reactive", true, 3, { "first" }));
        REQUIRE(execution->attach("native", std::make_shared<Recorder>("/native"), 4));
        REQUIRE(execution->suspend("first"));
        REQUIRE(execution->suspend("second"));
        REQUIRE(execution->suspend("native"));
        std::vector<std::future<interfaces::Result<bool>>> waiting;
        struct StopBeforeJoin
        {
            LocalExecution& execution;
            ~StopBeforeJoin()
            {
                execution.stop();
            }
        } cleanup{ *execution };
        for (const auto* identity : { "first", "second", "reactive" })
        {
            const bool reactive = std::string_view(identity) == "reactive";
            interfaces::SimulationViewContext context{ identity };
            if (!reactive)
            {
                context.rate = interfaces::RationalRate{ 100, 1 };
            }
            auto bound = execution->bindEndpoint(context);
            REQUIRE(bound);
            waiting.push_back(std::async(std::launch::async,
                                         [execution, endpoint = bound.getValue(), reactive]
                                         {
                                             for (;;)
                                             {
                                                 auto active = execution->step(
                                                     *endpoint, reactive ? std::nullopt : std::optional<int64_t>(0),
                                                     std::nullopt);
                                                 if (!active || !active.getValue())
                                                 {
                                                     return active;
                                                 }
                                             }
                                         }));
        }
        runFor(*execution, 10);
        for (auto& waiter : waiting)
        {
            CHECK(waiter.wait_for(0ms) == std::future_status::timeout);
        }
        bool failed = false;
        SUBCASE("stop")
        {
            execution->stop();
        }
        SUBCASE("failure")
        {
            failed = true;
            execution->fail({ interfaces::StatusCode::eDataLoss, "terminal wake" });
        }
        for (auto& waiter : waiting)
        {
            REQUIRE(waiter.wait_for(1s) == std::future_status::ready);
            auto outcome = waiter.get();
            if (failed)
            {
                REQUIRE_FALSE(outcome);
                CHECK(outcome.getError().code == interfaces::StatusCode::eDataLoss);
            }
            else
            {
                REQUIRE(outcome);
                CHECK_FALSE(outcome.getValue());
            }
        }
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A native participant cannot read or write through the owner during its native call")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto reader = std::make_shared<OwnerReader>();
        reader->owner = execution.get();
        REQUIRE(execution->create());
        REQUIRE(execution->attach("reader", reader, 1));
        auto started = execution->start(interfaces::Duration(15));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        REQUIRE(execution->close(true));
        // Two activations, each attempting an owner lease, write and batch write.
        CHECK(reader->codes ==
              std::vector<std::optional<interfaces::StatusCode>>(6, interfaces::StatusCode::ePreconditionFailed));
    }

    TEST_CASE("A thrown StatusError keeps its status")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto failing = std::make_shared<FailingStart>();
        failing->throwStatus = true;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("failing", failing, 1));
        auto started = execution->start(interfaces::Duration(10));
        REQUIRE(started);
        auto finished = execution->waitForTarget(*started.getValue());
        REQUIRE_FALSE(finished.hasValue());
        const auto& error = finished.getError();
        CHECK(error.code == interfaces::StatusCode::eNotFound);
        CHECK(error.message == "missing asset");
        CHECK(std::get<std::string>(error.details.at("asset")) == "/robot.usd");
        CHECK(std::get<std::string>(error.details.at("participant")) == "failing");
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A reactive participant's first interval is ignored")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("reactive", true, 1, {}));
        auto bound = execution->bindEndpoint(interfaces::SimulationViewContext{ "reactive" });
        REQUIRE(bound);
        auto& reactive = *bound.getValue();
        auto started = execution->start(interfaces::Duration(100));
        REQUIRE(started);
        // The first call only declares initial progress, so its interval schedules nothing.
        auto running = std::async(std::launch::async,
                                  [&]
                                  {
                                      std::vector<interfaces::Timestamp> times;
                                      auto active = execution->step(reactive, std::nullopt, interfaces::Duration(30));
                                      while (active && active.getValue())
                                      {
                                          times.push_back(reactive.time.load());
                                          active = execution->step(reactive, std::nullopt, std::nullopt);
                                      }
                                      return times;
                                  });
        REQUIRE(execution->waitForTarget(*started.getValue()));
        execution->stop();
        CHECK(running.get() == std::vector<interfaces::Timestamp>{ 0 });
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A native participant that fails to close keeps exclusive use until a retry succeeds")
    {
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 5s, 5s);
        auto reader = std::make_shared<OwnerReader>();
        reader->owner = execution.get();
        reader->closeFailures = 1;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("reader", reader, 1));
        auto started = execution->start(interfaces::Duration(5));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        CHECK_FALSE(execution->close(true).hasValue());
        CHECK(store->isExclusive());
        // A close that skips the failed participant still counts it as attached.
        REQUIRE(execution->close(false));
        CHECK(store->isExclusive());
        REQUIRE(execution->close(true));
        CHECK_FALSE(store->isExclusive());
    }

    TEST_CASE("Closing waits for a view read already inside the store")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", false, 1, {}));
        REQUIRE(execution->writeInput(std::string("/input"), "x", scalar(1.0f), std::nullopt));
        auto bound = execution->bindEndpoint(
            interfaces::SimulationViewContext{ "view", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(bound);
        auto& view = *bound.getValue();
        std::promise<void> entered;
        std::promise<void> release;
        auto released = release.get_future().share();
        store->onRead = [&entered, released]
        {
            entered.set_value();
            released.wait();
        };
        auto started = execution->start(std::nullopt);
        REQUIRE(started);
        auto reading = std::async(std::launch::async,
                                  [&]
                                  {
                                      REQUIRE(execution->step(view, 0, std::nullopt).getValue());
                                      return execution->read(view, std::string("/input"), "x", std::nullopt);
                                  });
        REQUIRE(entered.get_future().wait_for(5s) == std::future_status::ready);
        auto closing = std::async(std::launch::async, [&] { return execution->close(true); });
        // The read is still inside the store, so the stage stays held.
        CHECK(closing.wait_for(100ms) == std::future_status::timeout);
        CHECK(store->isExclusive());
        release.set_value();
        CHECK(first(reading.get()) == 1.0f);
        REQUIRE(closing.get());
        CHECK_FALSE(store->isExclusive());
        // After close, owner calls fail instead of reaching the store.
        CHECK(readSealed(*execution, *store, "/input", "x").getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(execution->writeInput(std::string("/input"), "x", scalar(2.0f), std::nullopt).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
    }

    TEST_CASE("A non-native participant that fails to close does not keep the store")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        auto failing = std::make_shared<FailingStart>();
        failing->closeFailures = 1;
        REQUIRE(execution->create());
        REQUIRE(execution->attach("failing", failing, 1));
        auto started = execution->start(interfaces::Duration(10));
        REQUIRE(started);
        CHECK_FALSE(execution->waitForTarget(*started.getValue()).hasValue());
        CHECK_FALSE(execution->close(true).hasValue());
        // It never used the store natively, so the store is released anyway.
        CHECK_FALSE(store->isExclusive());
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A participant attaches only with a capability its host can drive")
    {
        /** @brief Participant with a cadence but no capability a host can drive. */
        class Incapable final : public interfaces::IParticipant
        {
        public:
            interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
            {
                return interfaces::Timestamp(0);
            }

            interfaces::Result<void> close() override
            {
                return {};
            }
        };

        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        CHECK(execution->attach("incapable", std::make_shared<Incapable>(), 1).getError().code ==
              interfaces::StatusCode::eNotSupported);
        // Without an OVStage stage, a native-only participant cannot run; one with a view falls back to it.
        CHECK(execution->attach("native", std::make_shared<OwnerReader>(), 1).getError().code ==
              interfaces::StatusCode::eNotSupported);
        REQUIRE(execution->attach("both", std::make_shared<NativeCounter>(), 1));
        REQUIRE(execution->close(true));

        auto nativeStore = std::make_shared<FakeStore>();
        nativeStore->setNative(true);
        auto nativeExecution = makeExecution(nativeStore, 5s, 5s);
        REQUIRE(nativeExecution->create());
        CHECK(nativeExecution->attach("incapable", std::make_shared<Incapable>(), 1).getError().code ==
              interfaces::StatusCode::eNotSupported);
        REQUIRE(nativeExecution->attach("native", std::make_shared<OwnerReader>(), 1));
        // A store that stops being an OVStage stage before the first start rejects the run and stays untouched.
        nativeStore->setNative(false);
        CHECK(nativeExecution->start(interfaces::Duration(10)).getError().code == interfaces::StatusCode::eNotSupported);
        CHECK_FALSE(nativeStore->isExclusive());
        REQUIRE(nativeExecution->close(true));
    }
}

TEST_SUITE("Orchestration.ViewParticipants")
{
    TEST_CASE("Attaching a view participant requires a view factory")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = std::make_shared<LocalExecution>(store, 1s, 1s);
        REQUIRE(execution->create());
        auto result = execution->attach("view", std::make_shared<ViewProbe>(store), 1);
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eNotSupported);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A view activation holds an input lease from its admission until its step write completes it")
    {
        // The lease keeps a native participant, which steps under the gate's exclusive lease, from stepping while the
        // activation is open, whatever the order of the participants; a native activation instead drops it.
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto participant = std::make_shared<ViewProbe>(store);
        participant->host = execution;
        REQUIRE(execution->setViewFactory(
            [&](auto handle) -> std::shared_ptr<interfaces::ISimulationView>
            {
                participant->endpoint = std::static_pointer_cast<EndpointHandle>(handle)->lockEndpoint();
                return {};
            }));
        std::atomic<int> activations{ 0 };
        std::atomic<int> leased{ 0 };
        participant->executing = [&]
        {
            ++activations;
            // At its start and after it has run for a while, the open activation holds its lease.
            const bool atStart = participant->endpoint.lock()->inputs.has_value();
            std::this_thread::sleep_for(5ms);
            if (atStart && participant->endpoint.lock()->inputs.has_value())
            {
                ++leased;
            }
        };
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", participant, 1));
        auto started = execution->start(interfaces::Duration(30));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        CHECK_GT(activations.load(), 1);
        CHECK_EQ(leased.load(), activations.load());
        // Each completed activation released its lease before its publication was acknowledged (ViewProbe), and no
        // activation is open once the run reached its target.
        CHECK_FALSE(participant->endpoint.lock()->inputs.has_value());
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Suspending an admitted activation does not defer its publication acknowledgement")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto participant = std::make_shared<ViewProbe>(store);
        participant->host = execution;
        REQUIRE(execution->setViewFactory(
            [&](auto handle) -> std::shared_ptr<interfaces::ISimulationView>
            {
                participant->endpoint = std::static_pointer_cast<EndpointHandle>(handle)->lockEndpoint();
                return {};
            }));
        std::promise<void> entered, released, acknowledged;
        auto release = released.get_future();
        auto published = acknowledged.get_future();
        participant->executing = [&]
        {
            entered.set_value();
            release.wait();
        };
        participant->acknowledged = [&] { acknowledged.set_value(); };
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", participant, 1));
        auto started = execution->start(interfaces::Duration(1));
        REQUIRE(started);
        REQUIRE(entered.get_future().wait_for(1s) == std::future_status::ready);
        REQUIRE(execution->suspend("view"));
        released.set_value();
        REQUIRE(execution->waitForTarget(*started.getValue()));
        CHECK(published.wait_for(500ms) == std::future_status::ready);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A bounded run seals its target while publication acknowledgement is still returning")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto participant = std::make_shared<ViewProbe>(store);
        participant->host = execution;
        REQUIRE(execution->setViewFactory(
            [&](auto handle) -> std::shared_ptr<interfaces::ISimulationView>
            {
                // A factory may consult the owner: it must run outside the host mutex.
                CHECK(execution->getCurrentTime() == 0);
                participant->endpoint = std::static_pointer_cast<EndpointHandle>(handle)->lockEndpoint();
                return {};
            }));
        std::promise<void> entered, released;
        auto release = released.get_future();
        participant->acknowledged = [&]
        {
            entered.set_value();
            release.wait();
        };
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", participant, 1));
        auto started = execution->start(interfaces::Duration(1));
        REQUIRE(started);
        CHECK(entered.get_future().wait_for(1s) == std::future_status::ready);
        CHECK(execution->waitForTarget(*started.getValue()));
        CHECK(execution->getCurrentTime() == 1);
        CHECK(execution->getState() == interfaces::SimulationState::ePaused);
        released.set_value();
        REQUIRE(execution->close(true));
        CHECK(participant->published == 1);
        CHECK(participant->stopped == 1);
    }

    TEST_CASE("A host-driven participant's endpoint handle cannot step it")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto participant = std::make_shared<ViewProbe>(store);
        participant->host = execution;
        std::shared_ptr<interfaces::details::IExecutionEndpoint> handle;
        REQUIRE(execution->setViewFactory(
            [&](auto created) -> std::shared_ptr<interfaces::ISimulationView>
            {
                participant->endpoint = std::static_pointer_cast<EndpointHandle>(created)->lockEndpoint();
                handle = created;
                return {};
            }));
        // Step through the handle while the host's activation is open: the host worker steps it, waiting for
        // publication acknowledgement, which a step through the handle would do outside its budget and closure.
        std::optional<interfaces::StatusCode> written;
        std::optional<interfaces::StatusCode> waited;
        participant->executing = [&]
        {
            if (written)
            {
                return;
            }
            auto step = handle->write({ 20, std::nullopt, {} }, {});
            written = step ? std::nullopt : std::optional<interfaces::StatusCode>(step.getError().code);
            auto reply = handle->waitForActivation({ std::chrono::steady_clock::now() + 100ms });
            waited = reply ? std::nullopt : std::optional<interfaces::StatusCode>(reply.getError().code);
        };
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", participant, 1));
        runFor(*execution, 11);
        REQUIRE(execution->close(true));
        CHECK(written == interfaces::StatusCode::ePreconditionFailed);
        CHECK(waited == interfaces::StatusCode::ePreconditionFailed);
        CHECK(participant->published > 0);
    }

    TEST_CASE("View publications acknowledge before admission and cancel work on exit")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 1s, 1s);
        auto participant = std::make_shared<ViewProbe>(store);
        participant->host = execution;
        REQUIRE(execution->setViewFactory(
            [&](auto handle) -> std::shared_ptr<interfaces::ISimulationView>
            {
                participant->endpoint = std::static_pointer_cast<EndpointHandle>(handle)->lockEndpoint();
                return {}; // This probe exercises dispatch without constructing a foundation view.
            }));
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", participant, 1));
        auto reconfigured = execution->setViewFactory({});
        REQUIRE_FALSE(reconfigured);
        CHECK(reconfigured.getError().code == interfaces::StatusCode::ePreconditionFailed);
        SUBCASE("Written and empty outputs are acknowledged, initialization is not")
        {
            runFor(*execution, 31);
            // The last callback may still be returning at the target boundary. close joins it.
            REQUIRE(execution->close(true));
            CHECK(participant->published == 4);
        }
        SUBCASE("A publication hook failure ends the run")
        {
            participant->failPublication = true;
            auto started = execution->start(interfaces::Duration(100));
            REQUIRE(started);
            auto outcome = execution->waitForTarget(*started.getValue());
            REQUIRE_FALSE(outcome);
            CHECK(outcome.getError().message == "publication hook");
            CHECK(std::get<std::string>(outcome.getError().details.at("participant")) == "view");
            REQUIRE(execution->close(true));
        }
        SUBCASE("Initialization failure does not invoke hooks on uninitialized state")
        {
            participant->failInitialization = true;
            auto started = execution->start(interfaces::Duration(100));
            REQUIRE(started);
            CHECK_FALSE(execution->waitForTarget(*started.getValue()));
            REQUIRE(execution->close(true));
            CHECK(participant->published == 0);
        }
        SUBCASE("Stop hook failures are reported once by close")
        {
            participant->failStop = true;
            runFor(*execution, 1);
            auto closed = execution->close(true);
            REQUIRE_FALSE(closed);
            CHECK(closed.getError().message == "stop hook");
            REQUIRE(execution->close(true));
        }
        CHECK(participant->stopped == (participant->failInitialization ? 0 : 1));
    }
}
