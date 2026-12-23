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
#include "isaacsim/common/interfaces/IParticipant.hpp"
#include "isaacsim/common/interfaces/ISimulationView.hpp"
#include "isaacsim/common/interfaces/Query.hpp"
#include "isaacsim/common/interfaces/Types.hpp"
#include "isaacsim/common/interfaces/details/IExecution.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using namespace test;

TEST_SUITE("Dynamic local participants")
{
    TEST_CASE("A pending dynamic view does not stall the existing roster and its position can be reused")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto baseline = std::make_shared<Recorder>("/baseline");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", baseline, 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        const auto mapping = store->getTimeMapping();
        REQUIRE(execution->attach("pending", false, 2, {}));
        REQUIRE(execution->startTo(20));
        REQUIRE(execution->waitForTarget(20));
        CHECK(execution->getCurrentTime() == 20);
        REQUIRE(execution->removeParticipant("pending"));
        CHECK(errorCode(execution->attach("pending", false, 2, {})) == interfaces::StatusCode::eAlreadyExists);
        REQUIRE(execution->attach("replacement", false, 2, {}));
        REQUIRE(execution->removeParticipant("replacement"));
        REQUIRE(execution->startTo(30));
        REQUIRE(execution->waitForTarget(30));
        CHECK(store->getTimeMapping()->roleCount == mapping->roleCount);
        CHECK(store->getTimeMapping()->timeZeroOrdinal == mapping->timeZeroOrdinal);
        REQUIRE(execution->close(true));
        CHECK(baseline->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30 });
    }

    TEST_CASE("A dynamic host participant initializes and executes on a fresh timeline without rewriting history")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->startTo(100));
        REQUIRE(execution->waitForTarget(100));
        auto counter = std::make_shared<Counter>();
        REQUIRE(execution->attach("counter", counter, 2));
        REQUIRE(execution->startTo(125));
        REQUIRE(execution->waitForTarget(125));
        REQUIRE(execution->removeParticipant("counter"));
        CHECK(first(readSealed(*execution, *store, "/counter", "count")) == 20.0f);
        REQUIRE(execution->startTo(140));
        REQUIRE(execution->waitForTarget(140));
        CHECK(first(readSealed(*execution, *store, "/counter", "count")) == 20.0f);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Removal drains an admitted activation and preserves its final output")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        auto participant = std::make_shared<BlockingWriter>(0);
        auto entered = participant->entered.get_future();
        REQUIRE(execution->attach("blocking", participant, 2));
        REQUIRE(execution->startTo(30));
        REQUIRE(entered.wait_for(1s) == std::future_status::ready);
        auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("blocking"); });
        CHECK(removal.wait_for(20ms) == std::future_status::timeout);
        participant->released.set_value();
        REQUIRE(removal.wait_for(1s) == std::future_status::ready);
        REQUIRE(removal.get());
        REQUIRE(execution->waitForTarget(30));
        CHECK(first(readSealed(*execution, *store, "/blocking", "time")) == 0.0f);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Removing a parked view wakes it and fences all old endpoint calls")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        REQUIRE(execution->attach("view", false, 2, {}));
        auto bound = execution->bind({ "view", interfaces::RationalRate{ 100000000, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        auto waiting = std::async(std::launch::async, [&] { return endpoint->waitForActivation({}); });
        CHECK(waiting.wait_for(20ms) == std::future_status::timeout);
        REQUIRE(execution->removeParticipant("view"));
        REQUIRE(waiting.wait_for(1s) == std::future_status::ready);
        CHECK(errorCode(waiting.get()) == interfaces::StatusCode::eUnavailable);
        CHECK(errorCode(endpoint->open({})) == interfaces::StatusCode::eUnavailable);
        CHECK(errorCode(endpoint->getBinding()) == interfaces::StatusCode::eUnavailable);
        CHECK(errorCode(endpoint->participantFailed("obsolete")) == interfaces::StatusCode::eUnavailable);
        REQUIRE(execution->startTo(20));
        REQUIRE(execution->waitForTarget(20));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Dynamic changes validate positions, modes and dependent consumers")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", std::make_shared<Recorder>("/producer"), 1));
        REQUIRE(execution->attach("consumer", std::make_shared<ReactiveViewRecorder>(), 2, true, { "producer" }));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        CHECK(errorCode(execution->attach("outside", false, std::numeric_limits<uint32_t>::max() - 1, {})) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(errorCode(execution->attach("reactive", true, 3, {})) == interfaces::StatusCode::eNotSupported);
        CHECK(errorCode(execution->attach("initializer", false, 3, {}, true)) == interfaces::StatusCode::eNotSupported);
        CHECK(errorCode(execution->removeParticipant("producer")) == interfaces::StatusCode::eNotSupported);
        CHECK(errorCode(execution->removeParticipant("consumer")) == interfaces::StatusCode::eNotSupported);
        CHECK(errorCode(execution->removeParticipant("missing")) == interfaces::StatusCode::eNotFound);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A dynamic host participant initializes in the first free slot and activates one nanosecond later")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->startTo(100));
        REQUIRE(execution->waitForTarget(100));
        REQUIRE(execution->attach("counter", std::make_shared<Counter>(), 2));
        // The store keeps only the latest value, so each target exposes the output sealed by then. Position 2
        // follows the baseline's activation at 100, so initialization takes 101 and local time zero maps to 102.
        const auto latestAt = [&](interfaces::Timestamp target)
        {
            REQUIRE(execution->startTo(target));
            REQUIRE(execution->waitForTarget(target));
            return first(readSealed(*execution, *store, "/counter", "count"));
        };
        CHECK(latestAt(101) == -1.0f);
        CHECK(latestAt(102) == 0.0f);
        CHECK(latestAt(111) == 0.0f);
        CHECK(latestAt(112) == 10.0f);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Dynamic placement takes free slots, and growth follows reserved initializations")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->attach("spare", std::make_shared<Recorder>("/spare"), 2));
        REQUIRE(execution->startTo(100));
        REQUIRE(execution->waitForTarget(100));
        REQUIRE(execution->removeParticipant("spare"));
        SUBCASE("Without growth, a lower position fits before a reserved initialization")
        {
            // "later" grows the mapping and reserves (101, 3); "earlier" fits the free (101, 2) without growth.
            REQUIRE(execution->attach("later", std::make_shared<Recorder>("/later"), 3));
            REQUIRE(execution->attach("earlier", std::make_shared<Recorder>("/earlier"), 2));
            REQUIRE(execution->startTo(102));
            REQUIRE(execution->waitForTarget(102));
            CHECK(first(readSealed(*execution, *store, "/earlier", "time")) == 0.0f);
            CHECK(first(readSealed(*execution, *store, "/later", "time")) == 0.0f);
        }
        SUBCASE("Growth starts after every reserved initialization")
        {
            // "earlier" reserves (101, 2) first; the growth "later" needs cannot renumber it, so its segment starts at
            // 102, where "later" initializes, and its local time zero maps to 103.
            REQUIRE(execution->attach("earlier", std::make_shared<Recorder>("/earlier"), 2));
            REQUIRE(execution->attach("later", std::make_shared<Recorder>("/later"), 3));
            REQUIRE(execution->startTo(102));
            REQUIRE(execution->waitForTarget(102));
            CHECK(first(readSealed(*execution, *store, "/earlier", "time")) == 0.0f);
            CHECK(errorCode(readSealed(*execution, *store, "/later", "time")) == interfaces::StatusCode::eInvalidArgument);
            REQUIRE(execution->startTo(103));
            REQUIRE(execution->waitForTarget(103));
            CHECK(first(readSealed(*execution, *store, "/later", "time")) == 0.0f);
        }
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A dynamic host participant can be removed before it initializes")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto baseline = std::make_shared<Recorder>("/baseline");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", baseline, 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        auto late = std::make_shared<Recorder>("/late");
        REQUIRE(execution->attach("late", late, 2));
        REQUIRE(execution->removeParticipant("late"));
        REQUIRE(execution->startTo(30));
        REQUIRE(execution->waitForTarget(30));
        CHECK(late->activations.empty());
        CHECK(errorCode(readSealed(*execution, *store, "/late", "time")) == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(execution->close(true));
        CHECK(baseline->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30 });
    }

    TEST_CASE("A suspended dynamic participant can be removed and its position reused")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto baseline = std::make_shared<Recorder>("/baseline");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", baseline, 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        auto late = std::make_shared<Recorder>("/late");
        REQUIRE(execution->attach("late", late, 2));
        REQUIRE(execution->startTo(30));
        REQUIRE(execution->waitForTarget(30));
        REQUIRE(execution->suspend("late"));
        const auto activations = late->activations.size();
        REQUIRE(activations > 0);
        REQUIRE(execution->startTo(50));
        REQUIRE(execution->waitForTarget(50));
        REQUIRE(execution->removeParticipant("late"));
        CHECK(late->activations.size() == activations);
        REQUIRE(execution->attach("replacement", std::make_shared<Recorder>("/replacement"), 2));
        REQUIRE(execution->startTo(70));
        REQUIRE(execution->waitForTarget(70));
        CHECK(first(readSealed(*execution, *store, "/replacement", "time")) >= 0.0f);
        REQUIRE(execution->close(true));
        CHECK(baseline->times() == std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40, 50, 60, 70 });
    }

    TEST_CASE("Concurrent removals of one participant succeed once")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        auto participant = std::make_shared<BlockingWriter>(0);
        auto entered = participant->entered.get_future();
        REQUIRE(execution->attach("blocking", participant, 2));
        REQUIRE(execution->startTo(30));
        REQUIRE(entered.wait_for(1s) == std::future_status::ready);
        // Removals are serialized: whichever caller drains first succeeds, and the other then finds the identity
        // gone, whether it arrived during the drain or after it.
        auto firstRemoval = std::async(std::launch::async, [&] { return execution->removeParticipant("blocking"); });
        auto secondRemoval = std::async(std::launch::async, [&] { return execution->removeParticipant("blocking"); });
        CHECK(firstRemoval.wait_for(20ms) == std::future_status::timeout);
        CHECK(secondRemoval.wait_for(20ms) == std::future_status::timeout);
        participant->released.set_value();
        REQUIRE(firstRemoval.wait_for(1s) == std::future_status::ready);
        REQUIRE(secondRemoval.wait_for(1s) == std::future_status::ready);
        const auto results = std::vector<interfaces::Result<void>>{ firstRemoval.get(), secondRemoval.get() };
        CHECK(std::count_if(results.begin(), results.end(), [](const auto& result) { return result.hasValue(); }) == 1);
        CHECK(std::count_if(results.begin(), results.end(),
                            [](const auto& result)
                            { return !result && result.getError().code == interfaces::StatusCode::eNotFound; }) == 1);
        REQUIRE(execution->waitForTarget(30));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Live dynamic participants keep their timelines across a second growth")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        auto baseline = std::make_shared<Recorder>("/baseline");
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", baseline, 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        const auto protocol = store->getTimeMapping();
        REQUIRE(store->getMapping());
        CHECK(store->getMapping()->getSegments()->size() == 1);
        auto near = std::make_shared<Recorder>("/near");
        REQUIRE(execution->attach("near", near, 17));
        // The growth is recorded for readers of the published data, as the store's mapping.
        CHECK(store->getMapping()->getSegments()->size() == 2);
        // The store keeps only the latest value, so each target exposes the output sealed by then.
        const auto latestNear = [&](interfaces::Timestamp target)
        {
            REQUIRE(execution->startTo(target));
            REQUIRE(execution->waitForTarget(target));
            return first(readSealed(*execution, *store, "/near", "time"));
        };
        const auto nearAt40 = latestNear(40);
        const auto nearTimes = near->times();
        REQUIRE_FALSE(nearTimes.empty());
        // The second growth happens while the first dynamic participant has scheduled work.
        auto far = std::make_shared<Recorder>("/far");
        REQUIRE(execution->attach("far", far, 1000));
        auto low = std::make_shared<Recorder>("/low");
        REQUIRE(execution->attach("low", low, 3));
        CHECK(store->getMapping()->getSegments()->size() == 3);
        // /near keeps its global placement across the growth: each later target seals exactly one more activation.
        CHECK(latestNear(50) == nearAt40 + 10.0f);
        CHECK(latestNear(60) == nearAt40 + 20.0f);
        REQUIRE(execution->startTo(80));
        REQUIRE(execution->waitForTarget(80));
        REQUIRE(execution->removeParticipant("near"));
        REQUIRE(execution->removeParticipant("far"));
        REQUIRE(execution->removeParticipant("low"));
        REQUIRE(execution->startTo(100));
        REQUIRE(execution->waitForTarget(100));
        REQUIRE(execution->close(true));

        const auto expectedTimes = [](size_t count)
        {
            std::vector<interfaces::Timestamp> times;
            for (size_t index = 0; index < count; ++index)
            {
                times.push_back(static_cast<interfaces::Timestamp>(index * 10));
            }
            return times;
        };
        CHECK(baseline->times() == expectedTimes(11));
        CHECK(near->times() == expectedTimes(near->times().size()));
        CHECK(near->times().size() > nearTimes.size());
        CHECK(far->times() == expectedTimes(far->times().size()));
        CHECK_FALSE(far->times().empty());
        CHECK(low->times() == expectedTimes(low->times().size()));
        CHECK_FALSE(low->times().empty());
        CHECK(store->getTimeMapping()->roleCount == protocol->roleCount);
        CHECK(store->getTimeMapping()->timeZeroOrdinal == protocol->timeZeroOrdinal);
    }

    TEST_CASE("Starting after removing the last participant waits for a new attachment")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("only", std::make_shared<Recorder>("/only"), 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        REQUIRE(execution->removeParticipant("only"));
        CHECK(errorCode(execution->startTo(20)) == interfaces::StatusCode::ePreconditionFailed);
        CHECK(execution->getState() == interfaces::SimulationState::ePaused);
        CHECK(execution->getCurrentTime() == 10);
        auto next = std::make_shared<Recorder>("/next");
        REQUIRE(execution->attach("next", next, 1));
        REQUIRE(execution->startTo(20));
        REQUIRE(execution->waitForTarget(20));
        CHECK(next->times() == std::vector<interfaces::Timestamp>{ 0 });
        CHECK(first(readSealed(*execution, *store, "/next", "time")) == 0.0f);
        REQUIRE(execution->close(true));
    }

    TEST_CASE("Removing an initial participant during startup is rejected until it initializes")
    {
        class SlowInitialization final : public interfaces::IViewParticipant
        {
        public:
            std::promise<void> entered;
            std::promise<void> released;

            interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
            {
                entered.set_value();
                released.get_future().wait_for(2s);
                return {};
            }
            interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
            {
                return m_next;
            }
            interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
            {
                m_next = activation.time + 10;
                return false;
            }
            interfaces::Result<void> close() override
            {
                return {};
            }

        private:
            interfaces::Timestamp m_next = 0;
        };

        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        auto slow = std::make_shared<SlowInitialization>();
        auto entered = slow->entered.get_future();
        REQUIRE(execution->attach("slow", slow, 2));
        REQUIRE(execution->startTo(20));
        REQUIRE(entered.wait_for(1s) == std::future_status::ready);
        CHECK(errorCode(execution->removeParticipant("slow")) == interfaces::StatusCode::ePreconditionFailed);
        slow->released.set_value();
        REQUIRE(execution->waitForTarget(20));
        REQUIRE(execution->removeParticipant("slow"));
        REQUIRE(execution->close(true));
    }

    TEST_CASE("A removed host participant's view reports the removal")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
        REQUIRE(execution->startTo(10));
        REQUIRE(execution->waitForTarget(10));
        auto late = std::make_shared<Recorder>("/late");
        REQUIRE(execution->attach("late", late, 2));
        REQUIRE(execution->startTo(30));
        REQUIRE(execution->waitForTarget(30));
        REQUIRE(execution->removeParticipant("late"));
        auto data = late->getData();
        REQUIRE(static_cast<bool>(data));
        CHECK(errorCode(data->read(std::string("/late"), "time")) == interfaces::StatusCode::eUnavailable);
        CHECK(errorCode(data->write(std::string("/late"), "time", scalar(1.0f))) == interfaces::StatusCode::eUnavailable);
        const auto table = data->readAttributes(interfaces::Query(std::string("/late")), { "time" });
        REQUIRE_FALSE(table);
        CHECK(table.getError().code == interfaces::StatusCode::eUnavailable);
        CHECK(table.getError().message == "The participant was removed");
        REQUIRE(execution->close(true));
    }
}

TEST_CASE("A retiring participant instance stays reserved throughout cleanup and after a cleanup failure")
{
    class ClosingParticipant final : public interfaces::IViewParticipant
    {
    public:
        std::promise<void> closing;
        std::promise<void> release;
        bool failClose = false;
        int closeCalls = 0;
        interfaces::Timestamp next = 0;

        interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
        {
            return {};
        }
        interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
        {
            return next;
        }
        interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
        {
            next = activation.time + 10;
            return false;
        }
        interfaces::Result<void> close() override
        {
            if (++closeCalls == 1)
            {
                closing.set_value();
                release.get_future().wait_for(2s);
            }
            return failClose ? interfaces::Result<void>(interfaces::Unexpected(
                                   interfaces::Status{ interfaces::StatusCode::eInternalError, "Cleanup failed" })) :
                               interfaces::Result<void>{};
        }
    };

    bool failClose = false;
    SUBCASE("Successful cleanup")
    {
    }
    SUBCASE("Failed cleanup retains instance ownership")
    {
        failClose = true;
    }
    auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
    REQUIRE(execution->startTo(10));
    REQUIRE(execution->waitForTarget(10));
    auto participant = std::make_shared<ClosingParticipant>();
    participant->failClose = failClose;
    auto closing = participant->closing.get_future();
    REQUIRE(execution->attach("retiring", participant, 2));
    REQUIRE(execution->startTo(20));
    REQUIRE(execution->waitForTarget(20));
    auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("retiring"); });
    REQUIRE(closing.wait_for(1s) == std::future_status::ready);
    CHECK(errorCode(execution->attach("reuse", participant, 3)) == interfaces::StatusCode::eAlreadyExists);
    participant->release.set_value();
    REQUIRE(removal.wait_for(1s) == std::future_status::ready);
    auto removed = removal.get();
    CHECK(removed.hasValue() == !failClose);
    if (failClose)
    {
        CHECK(errorCode(execution->attach("reuse_after_failure", participant, 3)) ==
              interfaces::StatusCode::eAlreadyExists);
        participant->failClose = false;
    }
    REQUIRE(execution->close(true));
    CHECK(participant->closeCalls == (failClose ? 2 : 1));
}

TEST_CASE("Removal while a pause waits publishes admitted view output and acknowledges it without resuming")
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
    std::promise<void> entered, released;
    auto release = released.get_future();
    participant->executing = [&]
    {
        entered.set_value();
        release.wait_for(2s);
    };
    REQUIRE(execution->create());
    REQUIRE(execution->attach("view", participant, 1));
    REQUIRE(execution->start(std::nullopt));
    REQUIRE(entered.get_future().wait_for(1s) == std::future_status::ready);
    REQUIRE(execution->pause());
    // The activation at time zero is open, so the pause waits for it.
    REQUIRE(execution->getState() == interfaces::SimulationState::eRunning);
    auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("view"); });
    released.set_value();
    CHECK(removal.wait_for(1s) == std::future_status::ready);
    // If draining regresses, stop also makes the future finish so this test reports instead of hanging.
    if (removal.wait_for(0s) != std::future_status::ready)
    {
        execution->stop();
    }
    REQUIRE(removal.get());
    const auto after = execution->inspectTiming();
    CHECK(after.state == interfaces::SimulationState::ePaused);
    CHECK(after.currentTime == 0);
    CHECK_FALSE(after.activeTarget.has_value());
    CHECK(participant->published == 1);
    CHECK(participant->stopped == 1);
    CHECK(first(readSealed(*execution, *store, "/view", "value")) == 1.0f);
    REQUIRE(execution->close(true));
}

TEST_CASE("Owner close interrupts a removal waiting for an open application activation that a pause waits for")
{
    auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("view", false, 1, {}));
    const interfaces::SimulationViewContext context{ "view", interfaces::RationalRate{ 100000000, 1 } };
    auto bound = execution->bind(context);
    REQUIRE(bound);
    auto endpoint = bound.getValue();
    REQUIRE(endpoint->write({ 0, {}, {} }, {}));
    REQUIRE(execution->start(std::nullopt));
    interfaces::details::ExecutionCallContext wait;
    wait.deadline = std::chrono::steady_clock::now() + 1s;
    REQUIRE(endpoint->waitForActivation(wait));
    REQUIRE(execution->pause());
    REQUIRE(execution->getState() == interfaces::SimulationState::eRunning);
    auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("view"); });
    const auto until = std::chrono::steady_clock::now() + 1s;
    while (errorCode(execution->bind(context)) != interfaces::StatusCode::eNotFound &&
           std::chrono::steady_clock::now() < until)
    {
        std::this_thread::yield();
    }
    CHECK(errorCode(execution->bind(context)) == interfaces::StatusCode::eNotFound);
    auto closing = std::async(std::launch::async, [&] { return execution->close(true); });
    CHECK(closing.wait_for(1s) == std::future_status::ready);
    if (closing.wait_for(0s) != std::future_status::ready)
    {
        execution->stop();
    }
    REQUIRE(closing.get());
    REQUIRE(removal.wait_for(1s) == std::future_status::ready);
    CHECK(errorCode(removal.get()) == interfaces::StatusCode::ePreconditionFailed);
}

TEST_CASE("Removal while paused withdraws an activation admitted before the pause, which never opens")
{
    auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("view", false, 1, {}));
    const interfaces::SimulationViewContext context{ "view", interfaces::RationalRate{ 100000000, 1 } };
    auto bound = execution->bind(context);
    REQUIRE(bound);
    auto endpoint = bound.getValue();
    REQUIRE(endpoint->write({ 0, {}, {} }, {}));
    REQUIRE(execution->start(std::nullopt));
    // Nothing reports the admission; allow ample time so the activation at time zero is admitted. It opens only once
    // the view waits for it, which it does not do before the removal.
    std::this_thread::sleep_for(200ms);
    REQUIRE(execution->pause());
    // An admitted activation does not hold the pause up.
    REQUIRE(execution->getState() == interfaces::SimulationState::ePaused);
    auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("view"); });
    CHECK(removal.wait_for(1s) == std::future_status::ready);
    // If the withdrawal regresses, stopping makes the future finish so this test reports instead of hanging.
    if (removal.wait_for(0s) != std::future_status::ready)
    {
        execution->stop();
    }
    CHECK(removal.get());
    interfaces::details::ExecutionCallContext wait;
    wait.deadline = std::chrono::steady_clock::now() + 1s;
    CHECK_FALSE(endpoint->waitForActivation(wait).hasValue());
    CHECK(execution->getState() == interfaces::SimulationState::ePaused);
    REQUIRE(execution->close(true));
}

TEST_CASE("Removal reports a view's stop hook failure only once")
{
    auto store = std::make_shared<FakeStore>();
    auto execution = makeExecution(store, 2s, 2s);
    auto participant = std::make_shared<ViewProbe>(store);
    participant->host = execution;
    participant->failStop = true;
    REQUIRE(execution->setViewFactory(
        [&](auto handle) -> std::shared_ptr<interfaces::ISimulationView>
        {
            participant->endpoint = std::static_pointer_cast<EndpointHandle>(handle)->lockEndpoint();
            return {};
        }));
    REQUIRE(execution->create());
    REQUIRE(execution->attach("view", participant, 1));
    REQUIRE(execution->startTo(1));
    REQUIRE(execution->waitForTarget(1));
    CHECK(errorCode(execution->removeParticipant("view")) == interfaces::StatusCode::eInternalError);
    CHECK(participant->stopped == 1);
    REQUIRE(execution->close(true));
}

TEST_CASE("A dynamically bound application view activates at local zero and publishes after its inputs")
{
    auto store = std::make_shared<FakeStore>();
    auto execution = makeExecution(store, 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
    REQUIRE(execution->startTo(100));
    REQUIRE(execution->waitForTarget(100));
    const auto mapping = store->getTimeMapping();
    REQUIRE(execution->attach("agent", false, 2, {}));
    auto bound = execution->bind({ "agent", interfaces::RationalRate{ 100000000, 1 } });
    REQUIRE(bound);
    auto endpoint = bound.getValue();
    REQUIRE(endpoint->write({ 0, {}, {} }, {}));
    REQUIRE(execution->startTo(105));
    interfaces::details::ExecutionCallContext wait;
    wait.deadline = std::chrono::steady_clock::now() + 1s;
    auto active = endpoint->waitForActivation(wait);
    REQUIRE(active);
    REQUIRE(active.getValue().outcome == interfaces::details::ActivationOutcome::eActivation);
    CHECK(active.getValue().time == 0);
    CHECK(endpoint->getCurrentTime() == 0);
    CHECK(first(endpoint->read(interfaces::Query(std::string("/baseline")), "time", std::nullopt)) == 100.0f);
    REQUIRE(endpoint->stageWrite(interfaces::Query(std::string("/agent")), "value", scalar(42), std::nullopt));
    REQUIRE(endpoint->write({ 10, {}, {} }, {}));
    REQUIRE(execution->waitForTarget(105));
    CHECK(first(readSealed(*execution, *store, "/agent", "value")) == 42.0f);
    CHECK(store->getTimeMapping()->roleCount == mapping->roleCount);
    CHECK(store->getTimeMapping()->timeZeroOrdinal == mapping->timeZeroOrdinal);
    REQUIRE(execution->removeParticipant("agent"));
    CHECK(errorCode(endpoint->open({})) == interfaces::StatusCode::eUnavailable);
    REQUIRE(execution->startTo(120));
    REQUIRE(execution->waitForTarget(120));
    CHECK(first(readSealed(*execution, *store, "/agent", "value")) == 42.0f);
    REQUIRE(execution->close(true));
}

TEST_CASE("Native ordinal engines remain startup-only attachments and cannot be removed")
{
    auto store = std::make_shared<FakeStore>();
    store->setNative(true);
    auto execution = makeExecution(store, 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("engine", std::make_shared<NativeCounter>(), 1));
    REQUIRE(execution->startTo(10));
    REQUIRE(execution->waitForTarget(10));
    CHECK(errorCode(execution->attach("late_engine", std::make_shared<NativeCounter>(), 2)) ==
          interfaces::StatusCode::eNotSupported);
    CHECK(errorCode(execution->removeParticipant("engine")) == interfaces::StatusCode::eNotSupported);
    REQUIRE(execution->startTo(20));
    REQUIRE(execution->waitForTarget(20));
    REQUIRE(execution->close(true));
}

TEST_CASE("Dynamic attachment waits for the initial roster to finish startup")
{
    auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("initial", false, 1, {}));
    REQUIRE(execution->startTo(10));
    CHECK(errorCode(execution->attach("late", false, 2, {})) == interfaces::StatusCode::ePreconditionFailed);
    auto bound = execution->bind({ "initial", interfaces::RationalRate{ 100000000, 1 } });
    REQUIRE(bound);
    auto endpoint = bound.getValue();
    REQUIRE(endpoint->write({ 0, {}, {} }, {}));
    interfaces::details::ExecutionCallContext wait;
    wait.deadline = std::chrono::steady_clock::now() + 1s;
    auto active = endpoint->waitForActivation(wait);
    REQUIRE(active);
    REQUIRE(active.getValue().outcome == interfaces::details::ActivationOutcome::eActivation);
    REQUIRE(endpoint->write({ 20, {}, {} }, {}));
    REQUIRE(execution->waitForTarget(10));
    REQUIRE(execution->attach("late", false, 2, {}));
    REQUIRE(execution->removeParticipant("late"));
    REQUIRE(execution->close(true));
}

TEST_CASE("Automatic growth crosses the original control slot and preserves reactive ordering and retained history")
{
    auto store = std::make_shared<FakeStore>();
    auto execution = makeExecution(store, 2s, 2s);
    auto producer = std::make_shared<Recorder>("/producer");
    auto consumer = std::make_shared<ReactiveViewRecorder>();
    REQUIRE(execution->create());
    REQUIRE(execution->attach("producer", producer, 1));
    REQUIRE(execution->attach("consumer", consumer, 2, true, { "producer" }));
    REQUIRE(execution->writeInput(std::string("/kept"), "value", scalar(23), std::nullopt));
    REQUIRE(execution->startTo(20));
    REQUIRE(execution->waitForTarget(20));
    const auto wire = store->getTimeMapping();
    REQUIRE(wire);
    CHECK(wire->roleCount == 4);
    // Position three was the original control slot, so its first work must use the new segment.
    REQUIRE(execution->attach("first", std::make_shared<Counter>(), 3));
    REQUIRE(execution->startTo(45));
    REQUIRE(execution->waitForTarget(45));
    REQUIRE(execution->removeParticipant("first"));
    CHECK(first(readSealed(*execution, *store, "/counter", "count")) == 20.0f);
    CHECK(first(readSealed(*execution, *store, "/kept", "value", 5)) == 23.0f);
    REQUIRE(execution->attach("second", std::make_shared<Recorder>("/second"), 20));
    REQUIRE(execution->startTo(70));
    REQUIRE(execution->waitForTarget(70));
    REQUIRE(execution->removeParticipant("second"));
    CHECK(first(readSealed(*execution, *store, "/second", "time")) == 20.0f);
    CHECK(first(readSealed(*execution, *store, "/kept", "value", 5)) == 23.0f);
    CHECK(store->getTimeMapping()->roleCount == wire->roleCount);
    CHECK(store->getTimeMapping()->timeZeroOrdinal == wire->timeZeroOrdinal);
    REQUIRE(execution->startTo(100));
    REQUIRE(execution->waitForTarget(100));
    REQUIRE(execution->close(true));
    std::vector<interfaces::Timestamp> expected;
    for (interfaces::Timestamp time = 0; time <= 100; time += 10)
    {
        expected.push_back(time);
    }
    CHECK(producer->times() == expected);
    std::vector<interfaces::Timestamp> consumed;
    for (const auto& activation : consumer->activations)
    {
        consumed.push_back(activation.time);
    }
    CHECK(consumed == expected);
}

TEST_CASE("Growth refuses to invalidate replaced bounded targets and leaves the identity retryable")
{
    auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
    REQUIRE(execution->create());
    // Leave position one free for a retry that needs no growth.
    REQUIRE(execution->attach("producer", std::make_shared<Recorder>("/producer"), 2));
    REQUIRE(execution->startTo(10));
    REQUIRE(execution->waitForTarget(10));
    const auto far = std::numeric_limits<interfaces::Timestamp>::max() / 4 - 100;
    REQUIRE(execution->runUntil(far));
    REQUIRE(execution->runUntil(std::nullopt));
    auto rejected = execution->attach("retry", false, 100, {});
    REQUIRE_FALSE(rejected);
    CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
    // A partial mapping commit would make the previously accepted far target unrepresentable.
    REQUIRE(execution->runUntil(far));
    REQUIRE(execution->attach("retry", false, 1, {}));
    REQUIRE(execution->removeParticipant("retry"));
    auto stopping = execution->runUntil(0);
    REQUIRE(stopping);
    REQUIRE(stopping.getValue());
    REQUIRE(execution->waitForTarget(*stopping.getValue()));
    // Once a pause settles the old target, growth can proceed.
    REQUIRE(execution->attach("grown", false, 100, {}));
    REQUIRE(execution->removeParticipant("grown"));
    REQUIRE(execution->close(true));
}

TEST_CASE("Application-managed views join new segments and retry an invalid initial step without side effects")
{
    auto store = std::make_shared<FakeStore>();
    auto execution = makeExecution(store, 2s, 2s);
    auto baseline = std::make_shared<Recorder>("/baseline");
    REQUIRE(execution->create());
    REQUIRE(execution->attach("baseline", baseline, 1));
    REQUIRE(execution->startTo(100));
    REQUIRE(execution->waitForTarget(100));
    const auto wire = store->getTimeMapping();
    REQUIRE(wire);
    interfaces::Timestamp target = 100;
    for (const uint32_t position : { 17u, 1000u })
    {
        const auto identity = "application_" + std::to_string(position);
        REQUIRE(execution->attach(identity, false, position, {}));
        auto bound = execution->bind({ identity, interfaces::RationalRate{ 100000000, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        auto rejected = endpoint->write({ 1, {}, {} }, {});
        REQUIRE_FALSE(rejected);
        CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
        // A rejected first step leaves the registration inert, so the baseline can make progress before retry.
        target += 10;
        REQUIRE(execution->startTo(target));
        REQUIRE(execution->waitForTarget(target));
        CHECK(execution->getCurrentTime() == target);
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        target += 5;
        REQUIRE(execution->startTo(target));
        interfaces::details::ExecutionCallContext wait;
        wait.deadline = std::chrono::steady_clock::now() + 1s;
        auto activated = endpoint->waitForActivation(wait);
        REQUIRE(activated);
        REQUIRE(activated.getValue().outcome == interfaces::details::ActivationOutcome::eActivation);
        CHECK(activated.getValue().time == 0);
        CHECK(first(endpoint->read(interfaces::Query(std::string("/baseline")), "time", std::nullopt)) ==
              static_cast<float>(((target - 5) / 10) * 10));
        REQUIRE(endpoint->stageWrite(interfaces::Query(std::string("/application")), "value",
                                     scalar(static_cast<float>(position)), std::nullopt));
        REQUIRE(endpoint->write({ 10, {}, {} }, {}));
        REQUIRE(execution->waitForTarget(target));
        CHECK(first(readSealed(*execution, *store, "/application", "value")) == static_cast<float>(position));
        REQUIRE(execution->removeParticipant(identity));
        CHECK(errorCode(endpoint->open({})) == interfaces::StatusCode::eUnavailable);
        CHECK(store->getTimeMapping()->roleCount == wire->roleCount);
        CHECK(store->getTimeMapping()->timeZeroOrdinal == wire->timeZeroOrdinal);
    }
    REQUIRE(execution->startTo(150));
    REQUIRE(execution->waitForTarget(150));
    REQUIRE(execution->close(true));
    CHECK(baseline->times() ==
          std::vector<interfaces::Timestamp>{ 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150 });
}

TEST_CASE("Participant finalizers cannot reenter owner close during initialized or uninitialized removal")
{
    struct FinalizerEvidence
    {
        bool guarded = false;
        bool destroyed = false;
        std::optional<interfaces::StatusCode> closeError;
    };
    bool initialize = false;
    SUBCASE("Removed before first start")
    {
    }
    SUBCASE("Removed after initialization")
    {
        initialize = true;
    }
    auto evidence = std::make_shared<FinalizerEvidence>();
    auto execution = makeExecution(std::make_shared<FakeStore>(), 2s, 2s);
    REQUIRE(execution->create());
    REQUIRE(execution->attach("baseline", std::make_shared<Recorder>("/baseline"), 1));
    auto participant = std::shared_ptr<interfaces::IParticipant>(
        new Counter(),
        [owner = std::weak_ptr<LocalExecution>(execution), evidence](interfaces::IParticipant* value)
        {
            if (auto retained = owner.lock())
            {
                evidence->guarded = retained->isOnExecutionThread();
                // A regression should report a missing guard, rather than deadlock this test in close().
                if (evidence->guarded)
                {
                    evidence->closeError = errorCode(retained->close(true));
                }
            }
            delete value;
            evidence->destroyed = true;
        });
    REQUIRE(execution->attach("finalized", participant, 2));
    participant.reset();
    if (initialize)
    {
        REQUIRE(execution->startTo(1));
        REQUIRE(execution->waitForTarget(1));
    }
    REQUIRE(execution->removeParticipant("finalized"));
    CHECK(evidence->destroyed);
    CHECK(evidence->guarded);
    CHECK(evidence->closeError == interfaces::StatusCode::ePreconditionFailed);
    CHECK(execution->getState() == interfaces::SimulationState::ePaused);
    REQUIRE(execution->startTo(20));
    REQUIRE(execution->waitForTarget(20));
    REQUIRE(execution->close(true));
}
