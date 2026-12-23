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
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;
using ovstage::ActivationKind;

namespace
{

/** @brief The calling thread's activation of the simulation over a stage, as a context finds it. */
std::optional<ActivationKind> activationOn(int64_t stageId)
{
    return ovstage::lookupRunAccess(stageId).activation;
}

/** @brief Activation kinds that a participant's thread saw, in call order. */
struct Seen
{
    std::mutex mutex;
    std::vector<std::optional<ActivationKind>> kinds;

    void record(int64_t stageId)
    {
        const auto kind = activationOn(stageId);
        std::lock_guard<std::mutex> lock(mutex);
        kinds.push_back(kind);
    }

    std::vector<std::optional<ActivationKind>> get()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return kinds;
    }
};

/** @brief Native participant that records the activation its calls run in, and tries to take a lease during them. */
class NativeRecorder final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    explicit NativeRecorder(int64_t stageId) : m_stageId(stageId)
    {
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*init*/) override
    {
        seen.record(m_stageId);
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        seen.record(m_stageId);
        if (const auto access = ovstage::lookupRunAccess(m_stageId).access)
        {
            auto lease = access->acquire();
            ownLeaseGranted = ownLeaseGranted || lease.hasValue();
            if (!lease)
            {
                ownLease = lease.getError().code;
            }
        }
        if (blockNext.exchange(false))
        {
            entered.set_value();
            released.get_future().wait();
        }
        m_next = activation.time + 10;
        return false;
    }

    std::string getStagePopulation() const override
    {
        return {};
    }

    Seen seen;
    /** @brief The refusal of a lease taken during a native call, and whether one was granted. */
    std::optional<interfaces::StatusCode> ownLease;
    bool ownLeaseGranted = false;
    /** @brief Blocks the next execution, which then signals entered and waits for released. */
    std::atomic<bool> blockNext{ false };
    std::promise<void> entered;
    std::promise<void> released;

private:
    int64_t m_stageId;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/**
 * @brief Host-driven participant that records the activation its calls run in, and writes the run's input through the
 * stage's run access during each execution.
 */
class SharedRecorder final : public interfaces::IViewParticipant
{
public:
    explicit SharedRecorder(int64_t stageId) : m_stageId(stageId)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
    {
        seen.record(m_stageId);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        seen.record(m_stageId);
        if (const auto run = ovstage::findRunInput(m_stageId))
        {
            auto written = run->writeInput(interfaces::Query(std::string("/World")), "custom:value",
                                           interfaces::Values(array::Array(std::vector<float>{ 1.0f })), std::nullopt);
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!written)
            {
                writeFailures.push_back(written.getError().message);
            }
            ++writes;
        }
        m_next = activation.time + 10;
        return false;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    Seen seen;
    /** @brief Writes attempted during executions, and the messages of those refused. Guarded by m_mutex. */
    size_t writes = 0;
    std::vector<std::string> writeFailures;

private:
    int64_t m_stageId;
    std::mutex m_mutex;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/** @brief Host-driven participant that takes a lease from its close(), and records the refusal. */
class ClosingReader final : public interfaces::IViewParticipant
{
public:
    explicit ClosingReader(int64_t stageId) : m_stageId(stageId)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
    {
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        return false;
    }

    interfaces::Result<void> close() override
    {
        if (const auto access = ovstage::lookupRunAccess(m_stageId).access)
        {
            auto lease = access->acquire();
            refusal = lease ? std::string() : lease.getError().message;
        }
        return {};
    }

    /** @brief The message of the refused lease, or empty if one was granted. */
    std::optional<std::string> refusal;

private:
    int64_t m_stageId;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/**
 * @brief Native participant that executes every 10 ns and, once, waits between its activation at holdAt, whose output
 * is sealed, and its next activation request.
 */
class SealedNative final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        if (m_lastExecuted.load() == holdAt && !m_held.exchange(true))
        {
            entered.set_value();
            static_cast<void>(release.wait_for(10s));
        }
        return m_next.load();
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*init*/) override
    {
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + 10;
        m_lastExecuted = activation.time;
        return false;
    }

    std::string getStagePopulation() const override
    {
        return {};
    }

    interfaces::Timestamp holdAt = 0;
    mutable std::promise<void> entered;
    std::promise<void> released;
    std::shared_future<void> release = released.get_future().share();

private:
    std::atomic<interfaces::Timestamp> m_next{ 0 };
    std::atomic<interfaces::Timestamp> m_lastExecuted{ -1 };
    mutable std::atomic<bool> m_held{ false };
};

/** @brief A stage with a simulation over it; closes both. */
struct Fixture
{
    Fixture() : stageId(ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER "def Xform \"World\"\n{\n}\n"))
    {
        REQUIRE(stageId >= 0);
        simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
    }

    ~Fixture()
    {
        static_cast<void>(simulation->close());
        simulation.reset();
        ovstage::closeStage(stageId);
    }

    Fixture(const Fixture&) = delete;
    Fixture& operator=(const Fixture&) = delete;

    /** @brief The simulation's run access, as a context finds it in any state. */
    std::shared_ptr<ovstage::IRunAccess> access() const
    {
        auto found = ovstage::lookupRunAccess(stageId).access;
        REQUIRE(found);
        return found;
    }

    /** @brief Attach a native participant and step once, so the run is paused after its first start. */
    void stepOnce()
    {
        REQUIRE(simulation->attachParticipant("native", std::make_shared<NativeRecorder>(stageId), 1));
        REQUIRE(simulation->step(10ns));
    }

    int64_t stageId;
    std::shared_ptr<runtime::Simulation> simulation;
};

/**
 * @brief Runs a call on another thread and requires it to return within ten seconds.
 * @param[in] call Call to run.
 * @param[in] unblock Releases what the call may wait for, such as a lease this thread holds, before the failed check
 * waits for the call's thread.
 */
template <class Call>
auto returnsSoon(Call&& call, const std::function<void()>& unblock = {})
{
    auto result = std::async(std::launch::async, std::forward<Call>(call));
    const bool timely = result.wait_for(10s) == std::future_status::ready;
    if (!timely && unblock)
    {
        unblock();
    }
    // Waits for the call's thread before a failed check unwinds, so the call never outlives what it uses.
    REQUIRE_EQ(result.wait_for(10s), std::future_status::ready);
    REQUIRE(timely);
    return result.get();
}

/**
 * @brief Whether a lease that the calling thread takes now holds off the next start, as one taken while nothing runs
 * does: a start on the lease's own thread is then refused for the lease, and otherwise for the run's state.
 */
bool leaseIsIdle(runtime::Simulation& simulation, ovstage::IRunAccess& access)
{
    const auto lease = access.acquire();
    REQUIRE(lease);
    const auto started = simulation.play();
    REQUIRE_FALSE(started);
    const auto& message = started.getError().message;
    const bool forLease = message.find("which a start waits for") != std::string::npos;
    // Either refusal is recognized, so a reworded message fails the test instead of reading as the other.
    REQUIRE((forLease || message.find("must be PAUSED") != std::string::npos));
    // The lease reports a run in progress exactly when it does not hold off a start.
    CHECK_EQ(lease.getValue().isRunning(), !forLease);
    return forLease;
}

/** @brief Wait until close() has begun: a counted call from another thread, which never waits, is then refused. */
bool waitForClosing(const std::shared_ptr<ovstage::IRunAccess>& access)
{
    for (int attempt = 0; attempt < 1000; ++attempt)
    {
        if (std::async(std::launch::async, [&] { return !access->enterActivation().hasValue(); }).get())
        {
            return true;
        }
        std::this_thread::sleep_for(10ms);
    }
    return false;
}

} // namespace

TEST_SUITE("Orchestration.RunAccess")
{
    TEST_CASE("Each kind of activation marks the thread that runs it, until the activation ends")
    {
        Fixture fixture;
        auto native = std::make_shared<NativeRecorder>(fixture.stageId);
        auto timed = std::make_shared<SharedRecorder>(fixture.stageId);
        auto reactive = std::make_shared<SharedRecorder>(fixture.stageId);
        REQUIRE(fixture.simulation->attachParticipant("native", native, 1));
        REQUIRE(fixture.simulation->attachParticipant("timed", timed, 2));
        REQUIRE(fixture.simulation->attachParticipant("reactive", reactive, 3, true, { "native" }));
        REQUIRE(fixture.simulation->attachParticipant("view", false, 4));
        auto view =
            fixture.simulation->bindView(interfaces::SimulationViewContext{ "view", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);

        auto viewSeen = std::async(std::launch::async,
                                   [&]
                                   {
                                       std::vector<std::optional<ActivationKind>> kinds;
                                       while (view.getValue()->step().getValue())
                                       {
                                           kinds.push_back(activationOn(fixture.stageId));
                                       }
                                       // The last activation ended with the run.
                                       kinds.push_back(activationOn(fixture.stageId));
                                       return kinds;
                                   });
        REQUIRE(fixture.simulation->step(30ns));
        // The owner's thread is in no activation.
        CHECK_FALSE(activationOn(fixture.stageId).has_value());
        fixture.simulation->stop();
        const auto viewKinds = viewSeen.get();

        // Initialization, then executions at 0, 10, 20 and 30.
        const auto nativeKinds = native->seen.get();
        REQUIRE(nativeKinds.size() >= 4);
        for (const auto& kind : nativeKinds)
        {
            CHECK_EQ(kind, ActivationKind::eExclusive);
        }
        // A native participant already holds exclusive use, so it cannot also take a lease.
        CHECK_EQ(native->ownLease, interfaces::StatusCode::ePreconditionFailed);
        CHECK_FALSE(native->ownLeaseGranted);
        for (auto* participant : { timed.get(), reactive.get() })
        {
            const auto kinds = participant->seen.get();
            REQUIRE(kinds.size() >= 2);
            for (const auto& kind : kinds)
            {
                CHECK_EQ(kind, ActivationKind::eShared);
            }
        }
        REQUIRE(viewKinds.size() >= 2);
        for (size_t index = 0; index + 1 < viewKinds.size(); ++index)
        {
            CHECK_EQ(viewKinds[index], ActivationKind::eShared);
        }
        CHECK_FALSE(viewKinds.back().has_value());
    }

    TEST_CASE("While an activation is open, the latest published state is its input, and nothing publishes over it")
    {
        // A context serves a call outside activations from the latest published state (E9): during another
        // participant's open activation, that is the activation's input, as the floor stays at its input until it ends.
        Fixture fixture;
        REQUIRE(fixture.simulation->attachParticipant("writer", false, 1));
        REQUIRE(fixture.simulation->attachParticipant("observed", false, 2));
        auto writer = fixture.simulation->bindView(
            interfaces::SimulationViewContext{ "writer", interfaces::RationalRate{ 60, 1 } });
        auto observed = fixture.simulation->bindView(
            interfaces::SimulationViewContext{ "observed", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(writer);
        REQUIRE(observed);
        // The writer publishes, at each activation, its time in milliseconds as its output.
        const auto valueAt = [](interfaces::Timestamp time) { return static_cast<float>(time / 1'000'000); };
        auto writing = std::async(std::launch::async,
                                  [&]
                                  {
                                      while (writer.getValue()->step().getValue())
                                      {
                                          const float value = valueAt(writer.getValue()->getCurrentTime());
                                          const interfaces::Values values(array::Array(std::vector<float>(1, value)));
                                          REQUIRE(writer.getValue()->write(std::string("/World"), "value", values));
                                      }
                                  });
        const auto floor = [&]
        { return ovstage::WorldState::create(fixture.stageId).getValue()->getWriteFloor().getValue(); };
        // A call outside activations, on another thread, under its own lease.
        const auto latest = [&]
        {
            return std::async(std::launch::async,
                              [&]
                              {
                                  const auto lease = fixture.access()->acquire();
                                  REQUIRE(lease);
                                  auto values = ovstage::readPublished(
                                      fixture.stageId, interfaces::Query(std::string("/World")), "value", std::nullopt);
                                  REQUIRE(values);
                                  return std::get<array::Array>(values.getValue().getStorage())
                                      .flatten()
                                      .get<std::vector<float>>()
                                      .front();
                              })
                .get();
        };
        struct Held
        {
            interfaces::Timestamp time;
            float before;
            float after;
            uint64_t floorBefore;
            uint64_t floorAfter;
        };
        auto observing =
            std::async(std::launch::async,
                       [&]
                       {
                           std::optional<Held> held;
                           int activation = 0;
                           while (observed.getValue()->step().getValue())
                           {
                               if (++activation != 3)
                               {
                                   continue;
                               }
                               Held seen{ observed.getValue()->getCurrentTime(), latest(), 0.f, floor(), 0 };
                               // Held open with no staged output, while the writer is free to go on.
                               std::this_thread::sleep_for(100ms);
                               seen.after = latest();
                               seen.floorAfter = floor();
                               held = seen;
                           }
                           return held;
                       });
        REQUIRE(fixture.simulation->step(100ms));
        fixture.simulation->stop();
        writing.get();
        const auto held = observing.get();
        REQUIRE(held);
        CHECK_EQ(held->floorAfter, held->floorBefore);
        CHECK_EQ(held->before, valueAt(held->time));
        CHECK_EQ(held->after, valueAt(held->time));
    }

    TEST_CASE("A host-driven participant writes run input during its shared activation")
    {
        Fixture fixture;
        auto timed = std::make_shared<SharedRecorder>(fixture.stageId);
        REQUIRE(fixture.simulation->attachParticipant("timed", timed, 1));
        REQUIRE(fixture.simulation->step(20ns));
        CHECK_GT(timed->writes, 0u);
        // Only a native participant's exclusive call refuses the simulation's own input.
        CHECK(timed->writeFailures.empty());
    }

    TEST_CASE("A view whose run ends during its activation is no longer marked")
    {
        Fixture fixture;
        REQUIRE(fixture.simulation->attachParticipant("native", std::make_shared<NativeRecorder>(fixture.stageId), 1));
        REQUIRE(fixture.simulation->attachParticipant("view", false, 2));
        auto view =
            fixture.simulation->bindView(interfaces::SimulationViewContext{ "view", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        bool failure = false;
        SUBCASE("a stop")
        {
        }
        SUBCASE("a failure")
        {
            failure = true;
        }
        auto ended = std::async(std::launch::async,
                                [&]
                                {
                                    std::optional<ActivationKind> during;
                                    if (view.getValue()->step().getValue())
                                    {
                                        during = activationOn(fixture.stageId);
                                        // End the run from inside the activation, which then never completes.
                                        if (failure)
                                        {
                                            fixture.simulation->fail(interfaces::Status{
                                                interfaces::StatusCode::eInternalError, "failed on purpose", {} });
                                        }
                                        else
                                        {
                                            fixture.simulation->stop();
                                        }
                                    }
                                    return std::make_pair(during, activationOn(fixture.stageId));
                                });
        REQUIRE(fixture.simulation->play());
        const auto [during, after] = ended.get();
        CHECK_EQ(during, ActivationKind::eShared);
        CHECK_FALSE(after.has_value());
    }

    TEST_CASE("A view whose run is stopped while it is inside its activation is no longer marked")
    {
        Fixture fixture;
        REQUIRE(fixture.simulation->attachParticipant("native", std::make_shared<NativeRecorder>(fixture.stageId), 1));
        REQUIRE(fixture.simulation->attachParticipant("view", false, 2));
        auto view =
            fixture.simulation->bindView(interfaces::SimulationViewContext{ "view", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        std::promise<void> entered;
        std::promise<void> stopped;
        auto marks = std::async(std::launch::async,
                                [&]
                                {
                                    std::pair<std::optional<ActivationKind>, std::optional<ActivationKind>> seen;
                                    if (view.getValue()->step().getValue())
                                    {
                                        seen.first = activationOn(fixture.stageId);
                                        entered.set_value();
                                        stopped.get_future().wait();
                                        // The run ended while this thread was still in the activation.
                                        seen.second = activationOn(fixture.stageId);
                                    }
                                    else
                                    {
                                        entered.set_value();
                                    }
                                    static_cast<void>(view.getValue()->step());
                                    return seen;
                                });
        REQUIRE(fixture.simulation->play());
        entered.get_future().wait();
        fixture.simulation->stop();
        stopped.set_value();
        const auto [during, afterStop] = marks.get();
        CHECK_EQ(during, ActivationKind::eShared);
        CHECK_FALSE(afterStop.has_value());
    }

    TEST_CASE("A lease taken while nothing runs holds off every kind of start until released")
    {
        Fixture fixture;
        std::function<bool()> start;
        SUBCASE("the first start")
        {
            REQUIRE(fixture.simulation->attachParticipant("native", std::make_shared<NativeRecorder>(fixture.stageId), 1));
            start = [&] { return fixture.simulation->play().hasValue(); };
        }
        SUBCASE("a step")
        {
            fixture.stepOnce();
            start = [&] { return fixture.simulation->step(10ns).hasValue(); };
        }
        SUBCASE("a step to a target")
        {
            fixture.stepOnce();
            start = [&] { return fixture.simulation->stepTo(fixture.simulation->getCurrentTime() + 10).hasValue(); };
        }
        SUBCASE("a run until a target")
        {
            fixture.stepOnce();
            start = [&] { return fixture.simulation->runUntil(fixture.simulation->getCurrentTime() + 10).hasValue(); };
        }
        SUBCASE("a run without a target")
        {
            fixture.stepOnce();
            start = [&] { return fixture.simulation->runUntil(std::nullopt).hasValue(); };
        }
        SUBCASE("play")
        {
            fixture.stepOnce();
            start = [&] { return fixture.simulation->play().hasValue(); };
        }
        CHECK_EQ(fixture.simulation->getState(), interfaces::SimulationState::ePaused);
        std::optional<ovstage::RunLease> lease = fixture.access()->acquire().getValue();
        auto starting = std::async(std::launch::async, start);
        CHECK_EQ(starting.wait_for(200ms), std::future_status::timeout);
        lease.reset();
        CHECK(starting.get());
        fixture.simulation->stop();
    }

    TEST_CASE("A lease taken during a run waits for a native call in progress, and does not hold off the run")
    {
        Fixture fixture;
        auto native = std::make_shared<NativeRecorder>(fixture.stageId);
        REQUIRE(fixture.simulation->attachParticipant("native", native, 1));
        REQUIRE(fixture.simulation->step(10ns));
        native->blockNext = true;
        REQUIRE(fixture.simulation->play());
        native->entered.get_future().wait();
        auto acquired = std::async(std::launch::async, [&] { return fixture.access()->acquire(); });
        CHECK_EQ(acquired.wait_for(200ms), std::future_status::timeout);
        native->released.set_value();
        {
            std::optional<ovstage::RunLease> lease = acquired.get().getValue();
            // A run in progress is not a start: changing its target does not wait for the lease.
            CHECK(returnsSoon(
                [&] { return fixture.simulation->runUntil(std::nullopt).hasValue(); }, [&] { lease.reset(); }));
        }
        fixture.simulation->stop();
    }

    TEST_CASE("A native participant executes only while no lease taken during a run is held, and holds off leases")
    {
        // Physics steps in a native activation, which takes the run's exclusive use, as does a native initialization,
        // where PhysX solves its warmup step: a context call outside an activation, which holds a lease for the whole
        // call, never overlaps a step, in either order.
        Fixture fixture;
        auto native = std::make_shared<NativeRecorder>(fixture.stageId);
        REQUIRE(fixture.simulation->attachParticipant("native", native, 1));
        REQUIRE(fixture.simulation->step(10ns));
        REQUIRE(fixture.simulation->play());
        const auto executions = [&] { return native->seen.get().size(); };
        const auto grows = [&](size_t from, std::chrono::milliseconds within)
        {
            const auto deadline = std::chrono::steady_clock::now() + within;
            while (std::chrono::steady_clock::now() < deadline)
            {
                if (executions() > from)
                {
                    return true;
                }
                std::this_thread::sleep_for(1ms);
            }
            return false;
        };
        REQUIRE(grows(executions(), 5s));
        {
            // A held lease keeps the native participant from starting another execution until it is released.
            auto lease = fixture.access()->acquire();
            REQUIRE(lease);
            CHECK_UNARY(lease.getValue().isRunning());
            const auto held = executions();
            CHECK_FALSE(grows(held, 200ms));
        }
        REQUIRE(grows(executions(), 5s));
        // An execution in progress keeps a lease waiting inside its acquisition until the execution returns.
        native->blockNext = true;
        native->entered.get_future().wait();
        std::atomic<bool> granted{ false };
        auto acquired = std::async(std::launch::async,
                                   [&]
                                   {
                                       auto lease = fixture.access()->acquire();
                                       granted = lease.hasValue();
                                       return lease;
                                   });
        CHECK_EQ(acquired.wait_for(200ms), std::future_status::timeout);
        CHECK_FALSE(granted.load());
        native->released.set_value();
        REQUIRE_EQ(acquired.wait_for(5s), std::future_status::ready);
        CHECK(acquired.get().hasValue());
        fixture.simulation->stop();
    }

    TEST_CASE("Back-to-back leases do not starve a start")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        std::atomic<bool> done{ false };
        std::atomic<int> taken{ 0 };
        std::atomic<int> refused{ 0 };
        const auto take = [&]
        {
            while (!done.load())
            {
                // Each lease is released at once; together the two threads keep taking new ones.
                if (access->acquire())
                {
                    ++taken;
                }
                else
                {
                    ++refused;
                }
            }
        };
        auto first = std::async(std::launch::async, take);
        auto second = std::async(std::launch::async, take);
        // Start once the threads are taking leases, so the start competes with them.
        while (taken.load() < 100)
        {
            std::this_thread::yield();
        }
        auto stepped = std::async(std::launch::async, [&] { return fixture.simulation->step(10ns).hasValue(); });
        CHECK_EQ(stepped.wait_for(10s), std::future_status::ready);
        done = true;
        first.get();
        second.get();
        CHECK(stepped.get());
        CHECK_EQ(refused.load(), 0);
    }

    TEST_CASE("A lease is refused once the simulation is closed")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        REQUIRE(fixture.simulation->close());
        const auto lease = access->acquire();
        REQUIRE_FALSE(lease);
        CHECK_EQ(lease.getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(lease.getError().message, "The simulation is closed");
    }

    TEST_CASE("Closing waits for an outstanding lease")
    {
        Fixture fixture;
        fixture.stepOnce();
        std::optional<ovstage::RunLease> lease = fixture.access()->acquire().getValue();
        auto closed = std::async(std::launch::async, [&] { return fixture.simulation->close().hasValue(); });
        CHECK_EQ(closed.wait_for(200ms), std::future_status::timeout);
        lease.reset();
        CHECK(closed.get());
    }

    TEST_CASE("A lease taken while close() runs waits for it, then is refused")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        std::optional<ovstage::RunLease> lease = access->acquire().getValue();
        auto closed = std::async(std::launch::async, [&] { return fixture.simulation->close().hasValue(); });
        REQUIRE(waitForClosing(access));
        auto refused = std::async(std::launch::async, [&] { return access->acquire(); });
        // close() waits for the first lease, and the new one waits for close().
        CHECK_EQ(refused.wait_for(200ms), std::future_status::timeout);
        lease.reset();
        CHECK(closed.get());
        const auto outcome = refused.get();
        REQUIRE_FALSE(outcome);
        CHECK_EQ(outcome.getError().message, "The simulation is closed");
    }

    TEST_CASE("A participant's close() is told the simulation is closing, not that a close failed")
    {
        Fixture fixture;
        auto reader = std::make_shared<ClosingReader>(fixture.stageId);
        REQUIRE(fixture.simulation->attachParticipant("reader", reader, 1));
        REQUIRE(fixture.simulation->step(10ns));
        REQUIRE(fixture.simulation->close());
        REQUIRE(reader->refusal.has_value());
        CHECK(reader->refusal->find("is closing") != std::string::npos);
        CHECK(reader->refusal->find("retry close()") == std::string::npos);
    }

    TEST_CASE("Closing waits for a call counted inside an activation, and refuses new ones once it has begun")
    {
        Fixture fixture;
        REQUIRE(fixture.simulation->attachParticipant("native", std::make_shared<NativeRecorder>(fixture.stageId), 1));
        REQUIRE(fixture.simulation->attachParticipant("view", false, 2));
        auto view =
            fixture.simulation->bindView(interfaces::SimulationViewContext{ "view", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        const auto access = fixture.access();
        std::promise<void> entered;
        std::promise<void> released;
        auto inside = std::async(std::launch::async,
                                 [&]
                                 {
                                     bool counted = false;
                                     if (view.getValue()->step().getValue())
                                     {
                                         auto call = access->enterActivation();
                                         // The activation excludes the step, so the call is served as inside it.
                                         counted = call.hasValue() && !call.getValue().isRunning();
                                         entered.set_value();
                                         released.get_future().wait();
                                     }
                                     else
                                     {
                                         entered.set_value();
                                     }
                                     static_cast<void>(view.getValue()->step());
                                     return counted;
                                 });
        REQUIRE(fixture.simulation->play());
        entered.get_future().wait();
        auto closed = std::async(std::launch::async, [&] { return fixture.simulation->close().hasValue(); });
        CHECK_EQ(closed.wait_for(200ms), std::future_status::timeout);
        // Once close() waits for the counted call, a new call from another thread is refused.
        CHECK(waitForClosing(access));
        released.set_value();
        CHECK(inside.get());
        CHECK(closed.get());
    }

    TEST_CASE("A call nested inside a lease starts after close() has begun")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        std::promise<void> leased;
        std::promise<void> closing;
        auto holder = std::async(std::launch::async,
                                 [&]
                                 {
                                     const auto lease = access->acquire();
                                     leased.set_value();
                                     closing.get_future().wait();
                                     // close() is waiting for this thread's lease; calls made under it must finish.
                                     return access->acquire().hasValue();
                                 });
        leased.get_future().wait();
        auto closed = std::async(std::launch::async, [&] { return fixture.simulation->close().hasValue(); });
        REQUIRE(waitForClosing(access));
        closing.set_value();
        CHECK_EQ(holder.wait_for(10s), std::future_status::ready);
        CHECK(holder.get());
        CHECK(closed.get());
    }

    TEST_CASE("A thread that holds a lease is refused waits that the lease would hold up")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        const auto refusalOf = [&](const std::function<interfaces::Result<void>()>& call)
        {
            return returnsSoon(
                [&]
                {
                    const auto lease = access->acquire();
                    REQUIRE(lease);
                    auto outcome = call();
                    return outcome ? std::optional<interfaces::StatusCode>() : outcome.getError().code;
                });
        };
        SUBCASE("a start, which waits for the lease")
        {
            CHECK_EQ(refusalOf([&] { return fixture.simulation->play(); }), interfaces::StatusCode::ePreconditionFailed);
            CHECK_EQ(
                refusalOf([&] { return fixture.simulation->stepTo(20); }), interfaces::StatusCode::ePreconditionFailed);
            CHECK_EQ(refusalOf(
                         [&]() -> interfaces::Result<void>
                         {
                             auto run = fixture.simulation->runUntil(std::nullopt);
                             return run ? interfaces::Result<void>() :
                                          interfaces::Result<void>(interfaces::Unexpected(run.getError()));
                         }),
                     interfaces::StatusCode::ePreconditionFailed);
        }
        SUBCASE("a wait for a pause")
        {
            CHECK_EQ(refusalOf(
                         [&]() -> interfaces::Result<void>
                         {
                             auto paused = fixture.simulation->waitUntilPaused(10s);
                             return paused ? interfaces::Result<void>() :
                                             interfaces::Result<void>(interfaces::Unexpected(paused.getError()));
                         }),
                     interfaces::StatusCode::ePreconditionFailed);
        }
        SUBCASE("close(), which leaves the run as it was")
        {
            CHECK_EQ(refusalOf([&] { return fixture.simulation->close(); }), interfaces::StatusCode::ePreconditionFailed);
            CHECK_EQ(fixture.simulation->getState(), interfaces::SimulationState::ePaused);
        }
        // Without the lease, the run starts.
        CHECK(fixture.simulation->step(10ns));
    }

    TEST_CASE("A thread that holds a lease takes another while a start waits for the first")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        // A lease taken on another thread while the start is pending waits for it through the blocking-wait hook,
        // which shows the start is pending.
        static std::promise<void> s_otherWaits;
        static std::atomic<bool> s_signaled{ false };
        s_otherWaits = std::promise<void>();
        s_signaled = false;
        const auto hook = [](void* state, void (*wait)(void* state))
        {
            if (!s_signaled.exchange(true))
            {
                s_otherWaits.set_value();
            }
            wait(state);
        };
        REQUIRE(ovstage::exchangeBlockingWaitHook(nullptr, hook));
        struct Unhook
        {
            ovstage::BlockingWaitHook hook;
            ~Unhook()
            {
                ovstage::exchangeBlockingWaitHook(hook, nullptr);
            }
        } unhook{ hook };
        std::promise<void> leased;
        std::promise<void> pending;
        // Lets the holder go on, also when a failed check leaves this scope, so no thread waits forever.
        struct Release
        {
            std::promise<void>& pending;
            bool released = false;
            void operator()()
            {
                if (!std::exchange(released, true))
                {
                    pending.set_value();
                }
            }
            ~Release()
            {
                (*this)();
            }
        } release{ pending };
        auto holder = std::async(std::launch::async,
                                 [&]
                                 {
                                     std::optional<ovstage::RunLease> first = access->acquire().getValue();
                                     leased.set_value();
                                     pending.get_future().wait();
                                     // The start waits for the first lease, so this one must not wait for the start.
                                     const bool second = access->acquire().hasValue();
                                     first.reset();
                                     return second;
                                 });
        leased.get_future().wait();
        auto stepped = std::async(std::launch::async, [&] { return fixture.simulation->step(10ns).hasValue(); });
        // Leases taken before the start is pending return at once; the first taken after it waits through the hook.
        auto other = std::async(std::launch::async,
                                [&]
                                {
                                    bool taken = true;
                                    const auto until = std::chrono::steady_clock::now() + 10s;
                                    while (!s_signaled.load() && taken && std::chrono::steady_clock::now() < until)
                                    {
                                        taken = access->acquire().hasValue();
                                    }
                                    return taken;
                                });
        const auto pendingSeen = s_otherWaits.get_future().wait_for(10s);
        release();
        REQUIRE_EQ(pendingSeen, std::future_status::ready);
        CHECK_EQ(holder.wait_for(10s), std::future_status::ready);
        CHECK(holder.get());
        CHECK(stepped.get());
        CHECK(other.get());
    }

    TEST_CASE("A start that would be refused does not wait for a lease")
    {
        Fixture fixture;
        fixture.stepOnce();
        fixture.simulation->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "failed on purpose", {} });
        std::optional<ovstage::RunLease> lease = fixture.access()->acquire().getValue();
        const auto started = returnsSoon([&] { return fixture.simulation->play(); }, [&] { lease.reset(); });
        REQUIRE_FALSE(started);
        CHECK_EQ(started.getError().message, "failed on purpose");
    }

    TEST_CASE("A start to a past target is refused for its target without waiting for a lease")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        const auto current = fixture.simulation->getCurrentTime();
        const auto refusals = [&]
        {
            std::vector<std::optional<interfaces::StatusCode>> codes;
            auto stepped = fixture.simulation->stepTo(current);
            codes.push_back(stepped ? std::nullopt : std::optional(stepped.getError().code));
            auto run = fixture.simulation->runUntil(current);
            codes.push_back(run ? std::nullopt : std::optional(run.getError().code));
            return codes;
        };
        const std::vector<std::optional<interfaces::StatusCode>> invalid{ interfaces::StatusCode::eInvalidArgument,
                                                                          interfaces::StatusCode::eInvalidArgument };
        SUBCASE("while another thread holds the lease")
        {
            std::optional<ovstage::RunLease> lease = access->acquire().getValue();
            CHECK_EQ(returnsSoon(refusals, [&] { lease.reset(); }), invalid);
        }
        SUBCASE("on the thread that holds the lease")
        {
            CHECK_EQ(returnsSoon(
                         [&]
                         {
                             const auto lease = access->acquire();
                             REQUIRE(lease);
                             return refusals();
                         }),
                     invalid);
        }
    }

    TEST_CASE("A lease taken on the stepping thread right after a bounded step reports that nothing runs")
    {
        Fixture fixture;
        SUBCASE("a native participant")
        {
            REQUIRE(fixture.simulation->attachParticipant("native", std::make_shared<NativeRecorder>(fixture.stageId), 1));
        }
        SUBCASE("a host-driven participant")
        {
            REQUIRE(fixture.simulation->attachParticipant("timed", std::make_shared<SharedRecorder>(fixture.stageId), 1));
        }
        const auto access = fixture.access();
        // A bounded step returns once the run reads paused, when no activation is open, so a lease taken at once is
        // idle every time, never racing the participant's step write.
        for (int step = 0; step < 50; ++step)
        {
            REQUIRE(fixture.simulation->step(10ns));
            REQUIRE_EQ(fixture.simulation->getState(), interfaces::SimulationState::ePaused);
            CHECK(leaseIsIdle(*fixture.simulation, *access));
        }
    }

    TEST_CASE("A native participant between its sealed output at a run's target and its next request keeps it running")
    {
        Fixture fixture;
        auto native = std::make_shared<SealedNative>();
        native->holdAt = 10;
        REQUIRE(fixture.simulation->attachParticipant("native", native, 1));
        const auto access = fixture.access();
        struct Release
        {
            std::promise<void>& released;
            bool done = false;
            void operator()()
            {
                if (!std::exchange(done, true))
                {
                    released.set_value();
                }
            }
            ~Release()
            {
                (*this)();
            }
        } release{ native->released };
        REQUIRE(fixture.simulation->runUntil(10));
        REQUIRE_EQ(native->entered.get_future().wait_for(10s), std::future_status::ready);
        // The run has not paused at its target: a lease taken now is running, and a start is refused for the state.
        CHECK_EQ(fixture.simulation->getState(), interfaces::SimulationState::eRunning);
        CHECK_FALSE(leaseIsIdle(*fixture.simulation, *access));
        release();
        REQUIRE(fixture.simulation->waitUntilPaused(10s).getValue());
        CHECK_EQ(fixture.simulation->getCurrentTime(), 10);
        CHECK(leaseIsIdle(*fixture.simulation, *access));
    }

    TEST_CASE("A simulation destroyed inside a context call on its stage stops its run and closes when the call returns")
    {
        const int64_t stageId = ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER "def Xform \"World\"\n{\n}\n");
        REQUIRE(stageId >= 0);
        auto simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("native", std::make_shared<NativeRecorder>(stageId), 1));
        REQUIRE(simulation->attachParticipant("view", false, 2));
        auto bound = simulation->bindView(interfaces::SimulationViewContext{ "view", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(bound);
        auto view = std::move(bound.getValue());
        // The view steps until the run ends, or for at most 30 s, so a run that never ends fails the test instead of
        // hanging it.
        auto stepping = std::async(std::launch::async,
                                   [view]
                                   {
                                       const auto until = std::chrono::steady_clock::now() + 30s;
                                       while (std::chrono::steady_clock::now() < until && view->step().getValue())
                                       {
                                       }
                                   });
        REQUIRE(simulation->play());
        const auto access = ovstage::lookupRunAccess(stageId).access;
        REQUIRE(access);
        std::promise<void> destroyed;
        auto caller = std::async(std::launch::async,
                                 [&]
                                 {
                                     const auto lease = access->acquire();
                                     REQUIRE(lease);
                                     // The last reference to the simulation goes inside the call.
                                     simulation.reset();
                                     destroyed.set_value();
                                     // The run ended while this thread still holds the lease.
                                     return stepping.wait_for(10s) == std::future_status::ready;
                                 });
        REQUIRE_EQ(destroyed.get_future().wait_for(10s), std::future_status::ready);
        REQUIRE_EQ(caller.wait_for(30s), std::future_status::ready);
        CHECK(caller.get());
        stepping.get();
        // The call's end closed the simulation and released the stage, although the view still holds it.
        CHECK_FALSE(ovstage::lookupRunAccess(stageId).access);
        view.reset();
        ovstage::closeStage(stageId);
    }

    TEST_CASE("A view whose run ends at any point of its stepping gets the outcome of the run")
    {
        bool failure = false;
        bool writing = false;
        SUBCASE("a stop")
        {
        }
        SUBCASE("a failure")
        {
            failure = true;
        }
        SUBCASE("a stop of a view that writes")
        {
            writing = true;
        }
        struct Outcome
        {
            bool ended = false;
            std::optional<interfaces::Status> error;
        };
        // The run can end while a step completes its activation, which the run's control refuses once the run ended.
        for (size_t round = 0; round < 1000; ++round)
        {
            Fixture fixture;
            REQUIRE(fixture.simulation->attachParticipant("view", false, 1));
            auto bound = fixture.simulation->bindView(
                interfaces::SimulationViewContext{ "view", interfaces::RationalRate{ 1000, 1 } });
            REQUIRE(bound);
            auto promise = std::make_shared<std::promise<Outcome>>();
            auto outcome = promise->get_future();
            // The view steps until the run ends, or for at most 30 s. The thread is detached, so a step that never
            // returns fails the test instead of hanging it.
            std::thread(
                [view = std::move(bound.getValue()), promise, writing]
                {
                    const auto until = std::chrono::steady_clock::now() + 30s;
                    while (std::chrono::steady_clock::now() < until)
                    {
                        const auto active = view->step();
                        if (writing && active && active.getValue())
                        {
                            // The write fails once the run has ended, which the next step reports.
                            static_cast<void>(view->write(
                                "/World", "label", interfaces::Values("source"), interfaces::WriteOptions{}));
                        }
                        if (!active || !active.getValue())
                        {
                            promise->set_value({ true, active ? std::nullopt : std::make_optional(active.getError()) });
                            return;
                        }
                    }
                    promise->set_value({});
                })
                .detach();
            REQUIRE(fixture.simulation->play());
            std::this_thread::sleep_for(std::chrono::microseconds(round * 53 % 3000));
            if (failure)
            {
                fixture.simulation->fail(
                    interfaces::Status{ interfaces::StatusCode::eInternalError, "failed on purpose", {} });
            }
            else
            {
                fixture.simulation->stop();
            }
            REQUIRE_EQ(outcome.wait_for(10s), std::future_status::ready);
            const auto ended = outcome.get();
            // A stop ends the stepping with false; a failure ends it with that failure, whenever it lands.
            CHECK(ended.ended);
            CHECK_EQ(ended.error.has_value(), failure);
            if (ended.error)
            {
                INFO("The step failed with ", static_cast<int>(ended.error->code), ": ", ended.error->message);
                CHECK_EQ(ended.error->code, interfaces::StatusCode::eInternalError);
                CHECK_EQ(ended.error->message, "failed on purpose");
                CHECK_EQ(ended.error->details.count(std::string(interfaces::details::g_kRunFailedDetail)), 1u);
            }
        }
    }

    TEST_CASE("A simulation destroyed inside a context call on its stage closes on that thread when the call returns")
    {
        const int64_t stageId = ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER "def Xform \"World\"\n{\n}\n");
        REQUIRE(stageId >= 0);
        auto simulation = std::make_shared<runtime::Simulation>(stageId, 60s, 15s);
        REQUIRE(simulation->create());
        bool native = false;
        bool running = false;
        SUBCASE("a native participant, running")
        {
            native = true;
            running = true;
        }
        SUBCASE("a native participant, paused")
        {
            native = true;
        }
        SUBCASE("a host-driven participant, running")
        {
            running = true;
        }
        SUBCASE("a host-driven participant, paused")
        {
        }
        if (native)
        {
            REQUIRE(simulation->attachParticipant("native", std::make_shared<NativeRecorder>(stageId), 1));
        }
        else
        {
            REQUIRE(simulation->attachParticipant("timed", std::make_shared<SharedRecorder>(stageId), 1));
        }
        REQUIRE(simulation->step(10ns));
        if (running)
        {
            REQUIRE(simulation->play());
        }
        const auto access = ovstage::lookupRunAccess(stageId).access;
        REQUIRE(access);
        const auto [registeredDuringCall, releasedAfterCall] = returnsSoon(
            [&]
            {
                bool registered = false;
                {
                    const auto lease = access->acquire();
                    REQUIRE(lease);
                    simulation.reset();
                    registered = ovstage::lookupRunAccess(stageId).access != nullptr;
                    // The run no longer serves callers that expect it, though it closes only after the call.
                    const auto* bound = dynamic_cast<const interfaces::details::IRunBoundData*>(access.get());
                    REQUIRE(bound != nullptr);
                    CHECK_FALSE(static_cast<bool>(bound->servedRun()));
                }
                // The registration lasted through the call, and the call's end closed the simulation on this thread.
                return std::make_pair(registered, !ovstage::lookupRunAccess(stageId).access);
            });
        CHECK(registeredDuringCall);
        CHECK(releasedAfterCall);
        ovstage::closeStage(stageId);
    }
}

namespace
{

namespace calls = isaacsim::common::exceptions::details;

/**
 * @brief Takes a lease on another thread under a call scope with @p budget and the cancellation @p cancelled, and
 * returns its outcome and how long it took; requires it within ten seconds.
 */
std::pair<interfaces::Result<ovstage::RunLease>, std::chrono::steady_clock::duration> acquireUnder(
    const std::shared_ptr<ovstage::IRunAccess>& access,
    std::optional<std::chrono::milliseconds> budget,
    std::function<bool()> cancelled = {})
{
    return returnsSoon(
        [&]
        {
            const auto start = std::chrono::steady_clock::now();
            const auto scope = calls::enterCallScope(
                budget ? std::optional<std::chrono::steady_clock::time_point>(start + *budget) : std::nullopt,
                cancelled, std::nullopt);
            auto lease = access->acquire();
            return std::make_pair(std::move(lease), std::chrono::steady_clock::now() - start);
        });
}

/** @brief The status code of a refused lease. */
interfaces::StatusCode refusalOf(const interfaces::Result<ovstage::RunLease>& lease)
{
    REQUIRE_FALSE(lease);
    return lease.getError().code;
}

} // namespace

TEST_SUITE("Orchestration.RunAccess under a call scope")
{
    TEST_CASE("A lease waiting for a pending start gives up at the deadline or once cancelled, holding nothing")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        std::optional<ovstage::RunLease> idle = access->acquire().getValue();
        // The step waits for the idle lease, and new leases wait for the step.
        auto stepped = std::async(std::launch::async, [&] { return fixture.simulation->step(10ns).hasValue(); });
        REQUIRE_EQ(stepped.wait_for(200ms), std::future_status::timeout);
        const auto [timed, waited] = acquireUnder(access, 100ms);
        CHECK_EQ(refusalOf(timed), interfaces::StatusCode::eTimeout);
        CHECK(waited >= 100ms);
        std::atomic<bool> gaveUp{ false };
        auto cancelled = std::async(
            std::launch::async, [&] { return acquireUnder(access, std::nullopt, [&] { return gaveUp.load(); }); });
        CHECK_EQ(cancelled.wait_for(200ms), std::future_status::timeout);
        gaveUp = true;
        CHECK_EQ(refusalOf(cancelled.get().first), interfaces::StatusCode::eCancelled);
        // Without a scope, a lease waits for the step as before.
        auto unbounded = std::async(std::launch::async, [&] { return access->acquire(); });
        CHECK_EQ(unbounded.wait_for(200ms), std::future_status::timeout);
        idle.reset();
        // The lease is released at once: held, it would hold off the step's publication.
        CHECK(unbounded.get().hasValue());
        CHECK(stepped.get());
        // The refused leases left nothing counted: the next step and close() do not wait for them.
        CHECK(returnsSoon([&] { return fixture.simulation->step(10ns).hasValue(); }));
        CHECK(returnsSoon([&] { return fixture.simulation->close().hasValue(); }));
    }

    TEST_CASE("A lease waiting for a publication gives up at the deadline, not as for a closed gate, holding nothing")
    {
        Fixture fixture;
        auto native = std::make_shared<NativeRecorder>(fixture.stageId);
        REQUIRE(fixture.simulation->attachParticipant("native", native, 1));
        REQUIRE(fixture.simulation->step(10ns));
        native->blockNext = true;
        REQUIRE(fixture.simulation->play());
        native->entered.get_future().wait();
        const auto access = fixture.access();
        const auto [timed, waited] = acquireUnder(access, 100ms);
        CHECK_EQ(refusalOf(timed), interfaces::StatusCode::eTimeout);
        CHECK(waited >= 100ms);
        std::atomic<bool> gaveUp{ false };
        auto cancelled = std::async(
            std::launch::async, [&] { return acquireUnder(access, std::nullopt, [&] { return gaveUp.load(); }); });
        CHECK_EQ(cancelled.wait_for(200ms), std::future_status::timeout);
        gaveUp = true;
        CHECK_EQ(refusalOf(cancelled.get().first), interfaces::StatusCode::eCancelled);
        native->released.set_value();
        // The refused leases took no input lease, so the run publishes and a lease is granted; close() does not wait
        // for them either.
        CHECK(returnsSoon([&] { return access->acquire().hasValue(); }));
        fixture.simulation->stop();
        CHECK(returnsSoon([&] { return fixture.simulation->close().hasValue(); }));
    }

    TEST_CASE("A lease waiting for a close() in progress gives up at the deadline instead of reporting the close")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        std::optional<ovstage::RunLease> lease = access->acquire().getValue();
        auto closed = std::async(std::launch::async, [&] { return fixture.simulation->close().hasValue(); });
        REQUIRE(waitForClosing(access));
        const auto [timed, waited] = acquireUnder(access, 100ms);
        CHECK_EQ(refusalOf(timed), interfaces::StatusCode::eTimeout);
        CHECK(waited >= 100ms);
        lease.reset();
        CHECK(closed.get());
        // Once the close finished, the same budget gets the close's refusal at once.
        const auto [refused, refusedAfter] = acquireUnder(access, 10s);
        REQUIRE_FALSE(refused);
        CHECK_EQ(refused.getError().message, "The simulation is closed");
        CHECK(refusedAfter < 10s);
    }

    TEST_CASE("A lease is refused when its budget is spent by the time it would be granted, and holds off no start")
    {
        Fixture fixture;
        fixture.stepOnce();
        const auto access = fixture.access();
        // Nothing to wait for, but the deadline has passed or the caller gave up.
        {
            const auto scope = calls::enterCallScope(std::chrono::steady_clock::now() - 1ms, {}, std::nullopt);
            CHECK_EQ(refusalOf(access->acquire()), interfaces::StatusCode::eTimeout);
        }
        {
            const auto scope = calls::enterCallScope(
                std::nullopt, [] { return true; }, std::nullopt);
            CHECK_EQ(refusalOf(access->acquire()), interfaces::StatusCode::eCancelled);
        }
        {
            // A budget that is not spent grants the lease, which is idle and holds off a start as any other.
            const auto scope = calls::enterCallScope(
                std::chrono::steady_clock::now() + 10s, [] { return false; }, std::nullopt);
            std::optional<ovstage::RunLease> granted = access->acquire().getValue();
            auto stepped = std::async(std::launch::async, [&] { return fixture.simulation->step(10ns).hasValue(); });
            CHECK_EQ(stepped.wait_for(200ms), std::future_status::timeout);
            granted.reset();
            CHECK(stepped.get());
        }
        // The refused leases left nothing counted.
        CHECK(returnsSoon([&] { return fixture.simulation->step(10ns).hasValue(); }));
        CHECK(returnsSoon([&] { return fixture.simulation->close().hasValue(); }));
    }
}

namespace
{

/** @brief A run whose native participant keeps stepping, the way physics does, until it is stopped. */
struct SteppingRun
{
    SteppingRun() : native(std::make_shared<NativeRecorder>(fixture.stageId))
    {
        REQUIRE(fixture.simulation->attachParticipant("native", native, 1));
        REQUIRE(fixture.simulation->step(10ns));
        REQUIRE(fixture.simulation->play());
        REQUIRE(growsWithin(executions(), 5s));
    }

    /** @brief How many times the native participant has executed. */
    size_t executions()
    {
        return native->seen.get().size();
    }

    /** @brief Whether the native participant executes more than @p from times within @p within. */
    bool growsWithin(size_t from, std::chrono::milliseconds within)
    {
        const auto deadline = std::chrono::steady_clock::now() + within;
        while (std::chrono::steady_clock::now() < deadline)
        {
            if (executions() > from)
            {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    }

    Fixture fixture;
    std::shared_ptr<NativeRecorder> native;
};

/**
 * @brief Wait until the native step waits for the leases held: a lease taken on a thread that holds none then waits
 * for it, which a short call scope shows as a timeout.
 * @return True once seen; false if the step never waited.
 */
bool waitForWaitingStep(const std::shared_ptr<ovstage::IRunAccess>& access)
{
    for (int attempt = 0; attempt < 250; ++attempt)
    {
        const auto [lease, waited] = acquireUnder(access, 20ms);
        if (!lease && lease.getError().code == interfaces::StatusCode::eTimeout)
        {
            return true;
        }
    }
    return false;
}

/** @brief Lets a waiting thread go on once called, or when a failed check leaves the test's scope. */
struct Go
{
    std::promise<void> promise;
    bool given = false;
    void operator()()
    {
        if (!std::exchange(given, true))
        {
            promise.set_value();
        }
    }
    ~Go()
    {
        (*this)();
    }
};

} // namespace

TEST_SUITE("Orchestration.RunAccess while a native step waits")
{
    TEST_CASE("A lease requested while a native step waits for the leases held is granted after that step")
    {
        SteppingRun run;
        const auto access = run.fixture.access();
        std::optional<ovstage::RunLease> held = access->acquire().getValue();
        REQUIRE(waitForWaitingStep(access));
        const auto before = run.executions();
        std::atomic<size_t> executedAtGrant{ 0 };
        auto queued = std::async(std::launch::async,
                                 [&]
                                 {
                                     auto lease = access->acquire();
                                     executedAtGrant = run.executions();
                                     return lease.hasValue();
                                 });
        CHECK_EQ(queued.wait_for(100ms), std::future_status::timeout);
        held.reset();
        REQUIRE_EQ(queued.wait_for(10s), std::future_status::ready);
        CHECK(queued.get());
        // The step that waited ran before the lease that came after it was granted.
        CHECK_GT(executedAtGrant.load(), before);
        run.fixture.simulation->stop();
    }

    TEST_CASE("A thread that holds a lease takes another while a native step waits for the first")
    {
        SteppingRun run;
        const auto access = run.fixture.access();
        std::promise<void> leased;
        Go go;
        auto holder = std::async(std::launch::async,
                                 [&]
                                 {
                                     std::optional<ovstage::RunLease> first = access->acquire().getValue();
                                     leased.set_value();
                                     go.promise.get_future().wait();
                                     // The step waits for the first lease, so this one must not wait for the step.
                                     const bool second = access->acquire().hasValue();
                                     first.reset();
                                     return second;
                                 });
        leased.get_future().wait();
        const bool waiting = waitForWaitingStep(access);
        go();
        const bool timely = holder.wait_for(5s) == std::future_status::ready;
        if (!timely)
        {
            // Closing the gate ends the wait that would otherwise last forever.
            run.fixture.simulation->stop();
        }
        REQUIRE(waiting);
        REQUIRE(timely);
        CHECK(holder.get());
        run.fixture.simulation->stop();
    }

    TEST_CASE("A lease that the run's end overtakes behind a native step is granted as one taken once nothing runs")
    {
        // A call that came while the run was in progress, and waits behind a step when the run stops or fails, is not
        // refused, nor routed as running: it gets the lease of a call that comes once the run ended.
        const auto ends = { std::string("stop"), std::string("failure") };
        for (const auto& behind : { std::string("waiting step"), std::string("step in progress") })
        {
            for (const auto& end : ends)
            {
                CAPTURE(behind);
                CAPTURE(end);
                SteppingRun run;
                const auto access = run.fixture.access();
                std::optional<ovstage::RunLease> held;
                if (behind == "waiting step")
                {
                    held = access->acquire().getValue();
                    REQUIRE(waitForWaitingStep(access));
                }
                // Lets a native step held in progress go on, also when a failed check leaves this scope.
                struct Resume
                {
                    NativeRecorder& native;
                    bool armed = false;
                    void operator()()
                    {
                        if (std::exchange(armed, false))
                        {
                            native.released.set_value();
                        }
                    }
                    ~Resume()
                    {
                        (*this)();
                    }
                } resume{ *run.native };
                if (behind == "step in progress")
                {
                    run.native->blockNext = true;
                    run.native->entered.get_future().wait();
                    resume.armed = true;
                }
                auto queued = std::async(std::launch::async, [&] { return access->acquire(); });
                CHECK_EQ(queued.wait_for(100ms), std::future_status::timeout);
                if (end == "stop")
                {
                    run.fixture.simulation->stop();
                }
                else
                {
                    run.fixture.simulation->fail(
                        interfaces::Status{ interfaces::StatusCode::eInternalError, "failed on purpose", {} });
                }
                if (behind == "step in progress")
                {
                    // The step that began still holds the stage; the call waits for it, as before.
                    CHECK_EQ(queued.wait_for(100ms), std::future_status::timeout);
                    resume();
                }
                REQUIRE_EQ(queued.wait_for(10s), std::future_status::ready);
                const auto lease = queued.get();
                REQUIRE_MESSAGE(lease.hasValue(), (lease ? std::string() : lease.getError().message));
                CHECK_FALSE(lease.getValue().isRunning());
                held.reset();
            }
        }
    }

    TEST_CASE("A lease queued behind a native step while the run pauses is granted as one taken while nothing runs")
    {
        // The run was in progress when the call came; once it paused, the call is served as one that comes then, so
        // it does not report a run in progress and holds off the next start. A blocking-wait hook holds the queued
        // call after its wait for the gate until the pause has settled, as a thread that is slow to wake would.
        static std::atomic<std::thread::id> s_delayed{};
        static std::shared_future<void> s_paused;
        std::promise<void> paused;
        s_paused = paused.get_future().share();
        const auto hook = [](void* state, void (*wait)(void* state))
        {
            wait(state);
            if (s_delayed.load() == std::this_thread::get_id())
            {
                s_paused.wait();
            }
        };
        REQUIRE(ovstage::exchangeBlockingWaitHook(nullptr, hook));
        struct Unhook
        {
            ovstage::BlockingWaitHook hook;
            ~Unhook()
            {
                ovstage::exchangeBlockingWaitHook(hook, nullptr);
            }
        } unhook{ hook };
        SteppingRun run;
        const auto access = run.fixture.access();
        std::promise<void> leased;
        Go releaseFirst;
        Go releaseQueued;
        auto holder = std::async(std::launch::async,
                                 [&]
                                 {
                                     std::optional<ovstage::RunLease> lease = access->acquire().getValue();
                                     leased.set_value();
                                     releaseFirst.promise.get_future().wait();
                                 });
        std::promise<bool> granted;
        // Joined after the guard below lets its thread go on.
        std::future<void> queued;
        // Lets every thread go on, also when a failed check leaves this scope before their futures are joined.
        struct Finally
        {
            std::function<void()> call;
            ~Finally()
            {
                call();
            }
        } finally{ [&]
                   {
                       releaseFirst();
                       releaseQueued();
                       try
                       {
                           paused.set_value();
                       }
                       catch (const std::future_error&)
                       {
                       }
                   } };
        leased.get_future().wait();
        REQUIRE(waitForWaitingStep(access));
        queued = std::async(std::launch::async,
                            [&]
                            {
                                s_delayed = std::this_thread::get_id();
                                auto lease = access->acquire();
                                granted.set_value(lease.hasValue() && !lease.getValue().isRunning());
                                releaseQueued.promise.get_future().wait();
                            });
        auto notRunning = granted.get_future();
        CHECK_EQ(notRunning.wait_for(100ms), std::future_status::timeout);
        REQUIRE(run.fixture.simulation->pause());
        // The step that waited runs once the first lease is released, and the pause settles after it.
        releaseFirst();
        const auto settled = run.fixture.simulation->waitUntilPaused(std::chrono::seconds(10));
        REQUIRE(settled.hasValue());
        REQUIRE(settled.getValue());
        paused.set_value();
        REQUIRE_EQ(notRunning.wait_for(10s), std::future_status::ready);
        CHECK(notRunning.get());
        // The lease holds off the next start until it is released.
        auto started = std::async(std::launch::async, [&] { return run.fixture.simulation->play().hasValue(); });
        CHECK_EQ(started.wait_for(200ms), std::future_status::timeout);
        releaseQueued();
        queued.get();
        CHECK(started.get());
        run.fixture.simulation->stop();
    }

    TEST_CASE("A lease queued behind a native step gives up once its caller does")
    {
        SteppingRun run;
        const auto access = run.fixture.access();
        std::optional<ovstage::RunLease> held = access->acquire().getValue();
        REQUIRE(waitForWaitingStep(access));
        std::atomic<bool> gaveUp{ false };
        auto cancelled = std::async(
            std::launch::async, [&] { return acquireUnder(access, std::nullopt, [&] { return gaveUp.load(); }); });
        CHECK_EQ(cancelled.wait_for(200ms), std::future_status::timeout);
        gaveUp = true;
        CHECK_EQ(refusalOf(cancelled.get().first), interfaces::StatusCode::eCancelled);
        held.reset();
        run.fixture.simulation->stop();
    }

    TEST_CASE("A native step goes ahead while several threads take leases back to back")
    {
        // Each caller holds its lease while it waits for a lock that the others hold, as a context call waits for the
        // engine: without the step going first, the callers' leases overlap and the step never gets its turn.
        SteppingRun run;
        const auto access = run.fixture.access();
        std::mutex engine;
        std::atomic<bool> done{ false };
        std::vector<std::atomic<size_t>> calls(3);
        const auto caller = [&](size_t index)
        {
            while (!done.load())
            {
                auto lease = access->acquire();
                if (!lease)
                {
                    return;
                }
                {
                    std::lock_guard<std::mutex> lock(engine);
                    std::this_thread::sleep_for(20us);
                }
                ++calls[index];
            }
        };
        std::vector<std::future<void>> callers;
        for (size_t index = 0; index < calls.size(); ++index)
        {
            callers.push_back(std::async(std::launch::async, caller, index));
        }
        const auto calling = [&]
        {
            std::vector<size_t> counts;
            for (const auto& count : calls)
            {
                counts.push_back(count.load());
            }
            return counts;
        };
        const auto warm = std::chrono::steady_clock::now() + 10s;
        while (std::any_of(calls.begin(), calls.end(), [](const auto& count) { return count.load() < 50; }) &&
               std::chrono::steady_clock::now() < warm)
        {
            std::this_thread::sleep_for(1ms);
        }
        if (std::any_of(calls.begin(), calls.end(), [](const auto& count) { return count.load() < 50; }))
        {
            // Ending the run ends the callers' waits, so they can be joined before the test fails.
            run.fixture.simulation->stop();
            done = true;
            for (auto& pending : callers)
            {
                pending.get();
            }
            FAIL("the callers did not start calling");
        }
        const auto executed = run.executions();
        const auto before = calling();
        std::this_thread::sleep_for(1s);
        const auto during = run.executions() - executed;
        const auto after = calling();
        done = true;
        for (auto& pending : callers)
        {
            pending.get();
        }
        run.fixture.simulation->stop();
        // The step ran many times while every caller kept calling.
        CHECK_GE(during, 20u);
        for (size_t index = 0; index < calls.size(); ++index)
        {
            CHECK_GT(after[index], before[index]);
        }
    }
}
