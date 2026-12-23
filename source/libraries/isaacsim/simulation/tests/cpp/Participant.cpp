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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <chrono> // IWYU pragma: keep
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;

namespace
{

/**
 * @brief Make a simulation over a new in-memory stage with an /Output prim; the stage closes after the simulation.
 */
std::shared_ptr<runtime::Simulation> makeTestSimulation(interfaces::Duration startupTimeout = 60s,
                                                        interfaces::Duration activationTimeout = 15s)
{
    const auto stageId = ovstage::createSimulationStage();
    ovstage::definePrim(stageId, "/Output", "Xform");
    return std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId, startupTimeout, activationTimeout),
                                                [stageId](runtime::Simulation* simulation)
                                                {
                                                    delete simulation;
                                                    ovstage::closeStage(stageId);
                                                });
}

/** @brief One float value per path. */
interfaces::Values scalar(float value)
{
    return interfaces::Values(isaacsim::common::array::Array(std::vector<float>{ value }));
}

/** @brief Ordered record of events from participants and views on different threads. */
class Journal
{
public:
    void add(std::string event)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_events.push_back(std::move(event));
    }
    std::vector<std::string> events() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_events;
    }

private:
    mutable std::mutex m_mutex;
    std::vector<std::string> m_events;
};

/** @brief Fixed-period participant with scripted failures; inspect counters only after close. */
class FakeParticipant final : public interfaces::IViewParticipant
{
public:
    FakeParticipant(std::string name, interfaces::Duration period, Journal& journal)
        : m_name(std::move(name)), m_period(period), m_journal(journal)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        ++initializeCalls;
        m_journal.add("init:" + m_name);
        if (onInitialize)
        {
            onInitialize();
        }
        if (initializeThrows)
        {
            throw std::runtime_error("init boom");
        }
        if (initializeFailure)
        {
            return interfaces::Unexpected(interfaces::Status{ *initializeFailure, "engine unavailable" });
        }
        m_next = firstRequest;
        return {};
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        if (nextThrows)
        {
            throw std::runtime_error("schedule boom");
        }
        if (nextFailure)
        {
            return interfaces::Unexpected(interfaces::Status{ *nextFailure, "no schedule" });
        }
        return m_next;
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        activations.push_back(activation);
        m_journal.add("exec:" + m_name + "@" + std::to_string(activation.time));
        if (onExecute)
        {
            onExecute(activation.time);
        }
        if (failAt == activation.time)
        {
            if (throwNonStandard)
            {
                throw 42;
            }
            if (throwOnFailure)
            {
                throw std::runtime_error("boom");
            }
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "engine failed" });
        }
        m_next = repeatTime ? activation.time : activation.time + m_period.count();
        if (!publish(activation.time))
        {
            return false;
        }
        // Writing is what publishes output to reactive consumers.
        auto written = m_data->write(std::string("/Output"), m_name, scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }
    interfaces::Result<void> close() override
    {
        ++closeCalls;
        m_journal.add("close:" + m_name);
        if (onClose)
        {
            onClose();
        }
        if (closeThrows)
        {
            throw std::runtime_error("close boom");
        }
        if (closeFailures > 0)
        {
            --closeFailures;
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, "detach failed" });
        }
        return {};
    }

    std::function<bool(interfaces::Timestamp)> publish = [](interfaces::Timestamp) { return true; };
    std::function<void(interfaces::Timestamp)> onExecute;
    std::function<void()> onInitialize;
    std::function<void()> onClose;
    bool initializeThrows = false;
    bool nextThrows = false;
    std::optional<interfaces::StatusCode> nextFailure;
    bool throwNonStandard = false;
    bool closeThrows = false;
    std::optional<interfaces::StatusCode> initializeFailure;
    std::optional<interfaces::Timestamp> failAt;
    bool throwOnFailure = false;
    bool repeatTime = false;
    interfaces::Timestamp firstRequest = 0;
    int closeFailures = 0;
    std::vector<interfaces::ParticipantActivation> activations;
    int initializeCalls = 0;
    int closeCalls = 0;

private:
    std::string m_name;
    interfaces::Duration m_period;
    Journal& m_journal;
    interfaces::Timestamp m_next = 0;
    std::shared_ptr<interfaces::IData> m_data;
};

/** @brief Detect valid public attachment calls without invoking them. */
template <class... Arguments>
auto canAttach(int)
    -> decltype(std::declval<runtime::Simulation&>().attachParticipant("participant", std::declval<Arguments>()...),
                std::true_type{});
template <class... Arguments>
auto canAttach(...) -> std::false_type;

/** @brief Check the exact braced-string syntax that could otherwise narrow a string pointer to bool. */
template <class Participant>
auto canAttachProducerList(int) -> decltype(std::declval<runtime::Simulation&>().attachParticipant(
                                                "participant", std::declval<Participant>(), 1, { "producer" }),
                                            std::true_type{});
template <class Participant>
auto canAttachProducerList(...) -> std::false_type;

using BaseParticipant = std::shared_ptr<interfaces::IParticipant>;
using DerivedParticipant = std::shared_ptr<FakeParticipant>;
static_assert(decltype(canAttach<BaseParticipant, uint32_t>(0))::value);
static_assert(decltype(canAttach<DerivedParticipant, uint32_t>(0))::value);
static_assert(decltype(canAttach<DerivedParticipant, uint32_t, bool>(0))::value);
static_assert(decltype(canAttach<DerivedParticipant, uint32_t, bool, std::vector<std::string>>(0))::value);
static_assert(decltype(canAttach<std::nullptr_t, uint32_t>(0))::value);
static_assert(decltype(canAttach<bool, uint32_t, std::vector<std::string>>(0))::value);
static_assert(!decltype(canAttach<FakeParticipant*, uint32_t>(0))::value);
static_assert(!decltype(canAttach<FakeParticipant*, uint32_t, std::vector<std::string>>(0))::value);
static_assert(!decltype(canAttachProducerList<BaseParticipant>(0))::value);
static_assert(!decltype(canAttachProducerList<DerivedParticipant>(0))::value);
static_assert(!decltype(canAttachProducerList<FakeParticipant*>(0))::value);

std::string participantDetail(const interfaces::Status& error)
{
    const auto found = error.details.find("participant");
    return found == error.details.end() ? std::string{} : std::get<std::string>(found->second);
}

/** @brief Record each activation time of a view until stop. */
std::future<void> recordView(std::shared_ptr<runtime::SimulationView> view, Journal& journal, std::string name)
{
    return std::async(std::launch::async,
                      [view, &journal, name]
                      {
                          for (;;)
                          {
                              auto active = view->step();
                              if (!active || !active.getValue())
                              {
                                  return;
                              }
                              journal.add(name + "@" + std::to_string(view->getCurrentTime()));
                          }
                      });
}

} // namespace

TEST_SUITE("Orchestration.Participant")
{
    TEST_CASE("Native participants initialize in position order before time zero and close in reverse")
    {
        Journal journal;
        auto a = std::make_shared<FakeParticipant>("a", 10ms, journal);
        auto b = std::make_shared<FakeParticipant>("b", 10ms, journal);
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("b", b, 2));
        REQUIRE(simulation->attachParticipant("a", a, 1));
        REQUIRE(simulation->attachParticipant("view", false, 3));
        auto view = simulation->bindView(
            interfaces::SimulationViewContext{ "view", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE(view);
        auto worker = recordView(view.getValue(), journal, "view");

        CHECK(simulation->step(20ms));
        simulation->stop();
        worker.get();
        CHECK(simulation->close());

        CHECK(journal.events() == std::vector<std::string>{ "init:a", "init:b", "exec:a@0", "exec:b@0", "view@0",
                                                            "exec:a@10000000", "exec:b@10000000", "view@10000000",
                                                            "exec:a@20000000", "exec:b@20000000", "view@20000000",
                                                            "close:b", "close:a" });
        REQUIRE(a->activations.size() == 3);
        CHECK(a->activations[0].elapsed == 0ns);
        CHECK(a->activations[1].elapsed == 10ms);
        CHECK(a->activations[2].elapsed == 10ms);
    }

    TEST_CASE("Native output triggers selected reactive views and NoOutput does not")
    {
        Journal journal;
        auto producer = std::make_shared<FakeParticipant>("producer", 10ms, journal);
        producer->publish = [](interfaces::Timestamp time) { return time == 10'000'000 || time == 30'000'000; };
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("producer", producer, 1));
        REQUIRE(simulation->attachParticipant("observer", true, 2, { "producer" }));
        auto observer = simulation->bindView(interfaces::SimulationViewContext{ "observer" });
        REQUIRE(observer);
        Journal observed;
        auto worker = recordView(observer.getValue(), observed, "observer");

        CHECK(simulation->step(40ms));
        simulation->stop();
        worker.get();
        CHECK(simulation->close());
        CHECK(observed.events() == std::vector<std::string>{ "observer@0", "observer@10000000", "observer@30000000" });
    }

    TEST_CASE("Host-driven reactive attachment uses producer times and rejects fixed-rate trigger producers")
    {
        Journal journal;
        auto producer = std::make_shared<FakeParticipant>("producer", 10ms, journal);
        producer->publish = [](interfaces::Timestamp time) { return time == 10'000'000 || time == 30'000'000; };
        auto observer = std::make_shared<FakeParticipant>("observer", 1ms, journal);
        // A reactive attachment must never ask this participant for a cadence.
        observer->nextThrows = true;
        observer->publish = [](interfaces::Timestamp) { return false; };
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("producer", producer, 1));

        auto invalid = simulation->attachParticipant("observer", observer, 2, false, { "producer" });
        REQUIRE_FALSE(invalid);
        CHECK(invalid.getError().code == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(simulation->attachParticipant("observer", observer, 2, true, { "producer" }));

        REQUIRE(simulation->step(40ms));
        REQUIRE(simulation->close());
        REQUIRE(observer->activations.size() == 3);
        CHECK(observer->activations[0].time == 0);
        CHECK(observer->activations[0].elapsed == 0ns);
        CHECK(observer->activations[1].time == 10'000'000);
        CHECK(observer->activations[1].elapsed == 10ms);
        CHECK(observer->activations[2].time == 30'000'000);
        CHECK(observer->activations[2].elapsed == 20ms);
        CHECK(observer->initializeCalls == 1);
        CHECK(observer->closeCalls == 1);
    }

    TEST_CASE("Participant failures fail the run with attributed diagnostics")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto later = std::make_shared<FakeParticipant>("later", 10ms, journal);
        interfaces::StatusCode expectedCode = interfaces::StatusCode::eInternalError;
        std::string expectedMessage;
        // Empty when the failure races the later participant's independent initialization.
        std::optional<int> expectedLaterInitializations = 1;
        SUBCASE("Initialize error stops later initialization but is still closed")
        {
            engine->initializeFailure = interfaces::StatusCode::eNotSupported;
            expectedCode = interfaces::StatusCode::eNotSupported;
            expectedMessage = "engine unavailable";
            expectedLaterInitializations = 0;
        }
        SUBCASE("Execute error")
        {
            engine->failAt = 10'000'000;
            expectedMessage = "engine failed";
        }
        SUBCASE("Execute exception")
        {
            engine->failAt = 10'000'000;
            engine->throwOnFailure = true;
            expectedMessage = "Participant 'engine' threw: boom";
        }
        SUBCASE("Initialize exception")
        {
            engine->initializeThrows = true;
            expectedMessage = "Participant 'engine' threw: init boom";
            expectedLaterInitializations = 0;
        }
        SUBCASE("Next activation time error")
        {
            engine->nextFailure = interfaces::StatusCode::eOutOfRange;
            expectedCode = interfaces::StatusCode::eOutOfRange;
            expectedMessage = "no schedule";
            expectedLaterInitializations.reset();
        }
        SUBCASE("Next activation time exception")
        {
            engine->nextThrows = true;
            expectedMessage = "Participant 'engine' threw: schedule boom";
            expectedLaterInitializations.reset();
        }
        SUBCASE("Non-standard execute exception")
        {
            engine->failAt = 10'000'000;
            engine->throwNonStandard = true;
            expectedMessage = "Participant 'engine' threw an unknown exception";
        }
        SUBCASE("First activation must be time zero")
        {
            engine->firstRequest = 5;
            expectedCode = interfaces::StatusCode::eInvalidArgument;
            expectedMessage = "Participant 'engine' must request time zero for its first activation";
            expectedLaterInitializations.reset();
        }
        SUBCASE("Repeated activation time")
        {
            engine->repeatTime = true;
            expectedCode = interfaces::StatusCode::eInvalidArgument;
            expectedMessage = "Participant 'engine' requested a time that does not follow its previous activation";
        }
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        REQUIRE(simulation->attachParticipant("later", later, 2));

        auto result = simulation->step(30ms);
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == expectedCode);
        CHECK(result.getError().message == expectedMessage);
        CHECK(participantDetail(result.getError()) == "engine");
        CHECK(simulation->getState() == interfaces::SimulationState::eFailed);
        CHECK(simulation->close());
        CHECK(engine->closeCalls == 1);
        if (expectedLaterInitializations)
        {
            CHECK(later->initializeCalls == *expectedLaterInitializations);
        }
        // Every attempted initialization is closed exactly once.
        CHECK(later->closeCalls == later->initializeCalls);
    }

    TEST_CASE("A failed participant close is retained and retried")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        engine->closeFailures = 1;
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        CHECK(simulation->step(10ms));

        auto first = simulation->close();
        REQUIRE_FALSE(first);
        CHECK(first.getError().message == "detach failed");
        CHECK(participantDetail(first.getError()) == "engine");
        CHECK(simulation->close());
        CHECK(simulation->close());
        CHECK(engine->closeCalls == 2);
    }

    TEST_CASE("Stop during an activation lets execute finish before close")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        std::promise<void> entered;
        std::promise<void> release;
        auto released = release.get_future().share();
        engine->onExecute = [&](interfaces::Timestamp time)
        {
            if (time == 10'000'000)
            {
                entered.set_value();
                released.wait();
            }
        };
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        REQUIRE(simulation->play());
        REQUIRE(entered.get_future().wait_for(5s) == std::future_status::ready);
        simulation->stop();
        release.set_value();

        CHECK(simulation->close());
        // Publication reported after stop is ignored rather than turning a normal stop into a failure.
        CHECK(simulation->getState() == interfaces::SimulationState::eCompleted);
        CHECK(engine->closeCalls == 1);
        CHECK(journal.events().back() == "close:engine");
    }

    TEST_CASE("Native attachments are validated and unstarted participants are never initialized")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());

        auto null = simulation->attachParticipant("null", std::shared_ptr<interfaces::IParticipant>{}, 1);
        REQUIRE_FALSE(null);
        CHECK(null.getError().code == interfaces::StatusCode::eInvalidArgument);
        /** @brief Participant with a schedule but no capability the simulation can drive. */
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
        auto incapable = simulation->attachParticipant("incapable", std::make_shared<Incapable>(), 1);
        REQUIRE_FALSE(incapable);
        CHECK(incapable.getError().code == interfaces::StatusCode::eNotSupported);
        auto reserved = simulation->attachParticipant("reserved", engine, 0);
        REQUIRE_FALSE(reserved);
        CHECK(reserved.getError().code == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        auto duplicate = simulation->attachParticipant("duplicate", engine, 1);
        REQUIRE_FALSE(duplicate);
        CHECK(duplicate.getError().code == interfaces::StatusCode::eAlreadyExists);
        auto view = simulation->bindView(
            interfaces::SimulationViewContext{ "engine", isaacsim::common::interfaces::RationalRate{ 100, 1 } });
        REQUIRE_FALSE(view);
        CHECK(view.getError().code == interfaces::StatusCode::eInvalidArgument);

        CHECK(simulation->close());
        CHECK(engine->initializeCalls == 0);
        CHECK(engine->closeCalls == 0);
    }

    TEST_CASE("Close reports the first failure in reverse position order and survives throwing participants")
    {
        Journal journal;
        auto first = std::make_shared<FakeParticipant>("first", 10ms, journal);
        auto second = std::make_shared<FakeParticipant>("second", 10ms, journal);
        auto third = std::make_shared<FakeParticipant>("third", 10ms, journal);
        first->closeFailures = 1;
        second->closeThrows = true;
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("first", first, 1));
        REQUIRE(simulation->attachParticipant("second", second, 2));
        REQUIRE(simulation->attachParticipant("third", third, 3));
        CHECK(simulation->step(10ms));

        auto closed = simulation->close();
        REQUIRE_FALSE(closed);
        CHECK(closed.getError().message == "Participant 'second' threw: close boom");
        CHECK(participantDetail(closed.getError()) == "second");
        // Every participant was still attempted, last position first.
        const auto events = journal.events();
        CHECK(std::vector<std::string>(events.end() - 3, events.end()) ==
              std::vector<std::string>{ "close:third", "close:second", "close:first" });
        second->closeThrows = false;
        CHECK(simulation->close());
        CHECK(first->closeCalls == 2);
        CHECK(second->closeCalls == 2);
        CHECK(third->closeCalls == 1);
    }

    TEST_CASE("Startup timeout blames the participant whose initialization is running")
    {
        Journal journal;
        auto slow = std::make_shared<FakeParticipant>("zeta", 10ms, journal);
        auto waiting = std::make_shared<FakeParticipant>("alpha", 10ms, journal);
        std::promise<void> release;
        auto released = release.get_future().share();
        slow->onInitialize = [released] { released.wait(); };
        auto simulationOwner = makeTestSimulation(50ms, 1s);
        auto& simulation = *simulationOwner;
        REQUIRE(simulation.create());
        REQUIRE(simulation.attachParticipant("zeta", slow, 1));
        REQUIRE(simulation.attachParticipant("alpha", waiting, 2));

        auto result = simulation.step(10ms);
        release.set_value();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
        CHECK(result.getError().message == "Participant 'zeta' did not declare initial progress");
        CHECK(simulation.close());
        // The participant waiting for its turn never initialized, so it is not closed.
        CHECK(waiting->initializeCalls == 0);
        CHECK(waiting->closeCalls == 0);
        CHECK(slow->closeCalls == 1);
    }

    TEST_CASE("Close from a participant callback is rejected instead of joining its own thread")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        std::optional<interfaces::Result<void>> inner;
        engine->onExecute = [&](interfaces::Timestamp time)
        {
            if (time == 0)
            {
                inner = simulation->close();
            }
        };
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        CHECK(simulation->step(10ms));
        REQUIRE(inner);
        REQUIRE_FALSE(*inner);
        CHECK(inner->getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(simulation->close());
        CHECK(engine->closeCalls == 1);
    }

    TEST_CASE("Concurrent close calls close each participant once")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        // Wait for the first activation so the participant is initialized and owes a close.
        std::promise<void> started;
        engine->onExecute = [&](interfaces::Timestamp time)
        {
            if (time == 0)
            {
                started.set_value();
            }
        };
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        REQUIRE(simulation->play());
        REQUIRE(started.get_future().wait_for(5s) == std::future_status::ready);
        std::vector<std::future<interfaces::Result<void>>> closes;
        for (int index = 0; index < 4; ++index)
        {
            closes.push_back(std::async(std::launch::async, [&] { return simulation->close(); }));
        }
        for (auto& closed : closes)
        {
            CHECK(closed.get());
        }
        CHECK(engine->closeCalls == 1);
    }

    TEST_CASE("Destruction attempts an owed close once and never retries it")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        engine->closeFailures = 5;
        std::shared_ptr<runtime::SimulationView> view;
        {
            auto simulation = makeTestSimulation();
            REQUIRE(simulation->create());
            REQUIRE(simulation->attachParticipant("engine", engine, 1));
            REQUIRE(simulation->attachParticipant("observer", true, 2, { "engine" }));
            auto bound = simulation->bindView(interfaces::SimulationViewContext{ "observer" });
            REQUIRE(bound);
            view = bound.getValue();
            Journal observed;
            auto worker = recordView(view, observed, "observer");
            CHECK(simulation->step(10ms));
            simulation->stop();
            worker.get();
        }
        // The owner closed once on destruction; the surviving view keeps the execution alive.
        CHECK(engine->closeCalls == 1);
        view.reset();
        CHECK(engine->closeCalls == 1);
    }

    TEST_CASE("Callback close during a concurrent owner close is rejected instead of deadlocking")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        std::promise<void> entered;
        std::promise<void> closing;
        auto closingStarted = closing.get_future().share();
        std::optional<interfaces::Result<void>> inner;
        engine->onExecute = [&](interfaces::Timestamp time)
        {
            if (time != 10'000'000)
            {
                return;
            }
            entered.set_value();
            closingStarted.wait();
            // The owner close stops the run, then takes its join lock to join this worker. The stop is observable;
            // the lock is not, so a short bounded delay after the stop lets the owner take it first, which a close
            // that took the join lock before refusing a worker thread would deadlock on.
            auto timing = simulation->inspectTiming().getValue();
            const auto deadline = std::chrono::steady_clock::now() + 5s;
            while (timing.state == interfaces::SimulationState::eRunning && std::chrono::steady_clock::now() < deadline)
            {
                timing = simulation->waitForRunChange(timing, 100ms).getValue();
            }
            std::this_thread::sleep_for(20ms);
            inner = simulation->close();
        };
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        REQUIRE(simulation->play());
        REQUIRE(entered.get_future().wait_for(5s) == std::future_status::ready);
        auto owner = std::async(std::launch::async,
                                [&]
                                {
                                    closing.set_value();
                                    return simulation->close();
                                });
        REQUIRE(owner.wait_for(10s) == std::future_status::ready);
        CHECK(owner.get());
        REQUIRE(inner);
        REQUIRE_FALSE(*inner);
        CHECK(inner->getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(engine->closeCalls == 1);
    }

    TEST_CASE("Releasing the last owner reference on a participant worker tears down on another thread")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        // Shared so the teardown thread's set_value cannot outlive the promise.
        auto closed = std::make_shared<std::promise<void>>();
        auto closedFuture = closed->get_future();
        engine->onClose = [closed] { closed->set_value(); };
        std::promise<void> dropped;
        auto droppedFuture = dropped.get_future().share();
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        // The participant holds the only remaining reference and releases it on its own worker.
        engine->onExecute = [owner = simulation, droppedFuture](interfaces::Timestamp time) mutable
        {
            if (time != 10'000'000)
            {
                return;
            }
            droppedFuture.wait();
            owner.reset();
        };
        REQUIRE(simulation->play());
        simulation.reset();
        dropped.set_value();

        REQUIRE(closedFuture.wait_for(5s) == std::future_status::ready);
        runtime::waitForPendingTeardowns();
        CHECK(engine->closeCalls == 1);
    }

    TEST_CASE("A participant instance can be attached only once")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        auto again = simulation->attachParticipant("again", engine, 2);
        REQUIRE_FALSE(again);
        CHECK(again.getError().code == interfaces::StatusCode::eAlreadyExists);
        CHECK(simulation->close());
    }

    TEST_CASE("A participant's close() calling close() again is rejected instead of deadlocking")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        std::optional<interfaces::Result<void>> inner;
        engine->onClose = [&] { inner = simulation->close(); };
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        CHECK(simulation->step(10ms));

        auto closing = std::async(std::launch::async, [&] { return simulation->close(); });
        REQUIRE(closing.wait_for(10s) == std::future_status::ready);
        CHECK(closing.get());
        REQUIRE(inner);
        REQUIRE_FALSE(*inner);
        CHECK(inner->getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(engine->closeCalls == 1);
    }

    TEST_CASE("Closing before the first run releases attached participants")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        CHECK(engine.use_count() == 2);
        CHECK(simulation->close());
        CHECK(engine.use_count() == 1);
        CHECK(engine->initializeCalls == 0);
        CHECK(engine->closeCalls == 0);
    }

    TEST_CASE("Releasing the last owner reference from a participant's close() defers teardown")
    {
        Journal journal;
        auto engine = std::make_shared<FakeParticipant>("engine", 10ms, journal);
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("engine", engine, 1));
        CHECK(simulation->step(10ms));
        auto* raw = simulation.get();
        // The participant holds the only owner reference and drops it while close() is running.
        engine->onClose = [owner = std::move(simulation)]() mutable { owner.reset(); };
        CHECK(raw->close());
        runtime::waitForPendingTeardowns();
        CHECK(engine->closeCalls == 1);
    }
}
