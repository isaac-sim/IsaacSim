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
#include "isaacsim/common/interfaces/IWaitHandle.hpp"
#include "isaacsim/common/interfaces/Types.hpp"
#include "isaacsim/common/interfaces/details/IExecution.hpp"
#include "isaacsim/common/interfaces/details/ProgressionSchema.hpp"
#include "isaacsim/common/ovstage/IOrdinalParticipant.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace test;
using interfaces::details::ActivationOutcome;

namespace
{

/**
 * @brief A one-shot gate: the participant signals entered, then waits until released, at most ten seconds.
 * @details Declare it before the execution, whose destruction joins the participant workers that may still be in
 * wait().
 */
struct Hold
{
    std::promise<void> entered;
    std::promise<void> released;
    std::shared_future<void> release = released.get_future().share();
    bool isReleased = false;

    void wait()
    {
        entered.set_value();
        // Bounded, so a test that fails before releasing the hold reports instead of hanging.
        static_cast<void>(release.wait_for(10s));
    }

    void open()
    {
        if (!std::exchange(isReleased, true))
        {
            released.set_value();
        }
    }

    bool waitEntered()
    {
        return entered.get_future().wait_for(10s) == std::future_status::ready;
    }
};

/** @brief Host-driven participant whose initialization waits on a hold. */
class HeldInitialization final : public interfaces::IViewParticipant
{
public:
    explicit HeldInitialization(Hold& hold) : m_hold(hold)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
    {
        m_hold.wait();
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
        return {};
    }

private:
    Hold& m_hold;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/**
 * @brief Native participant that executes every 10 ns. Optional holds stop it in its initialization, in its activation
 * at holdAt, or between that activation's sealed output and its next request.
 */
class HeldNative final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        if (afterActivation && m_lastExecuted.load() == holdAt && !std::exchange(m_heldAfter, true))
        {
            afterActivation->wait();
        }
        return m_next.load();
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*init*/) override
    {
        if (initialization)
        {
            initialization->wait();
        }
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        if (activation.time == holdAt && inActivation)
        {
            inActivation->wait();
        }
        m_next = activation.time + 10;
        m_lastExecuted = activation.time;
        return false;
    }

    /** @brief Time of the last activation executed, or -1 before the first. */
    interfaces::Timestamp lastExecuted() const
    {
        return m_lastExecuted.load();
    }

    Hold* initialization = nullptr;
    Hold* inActivation = nullptr;
    Hold* afterActivation = nullptr;
    interfaces::Timestamp holdAt = 0;

private:
    std::atomic<interfaces::Timestamp> m_next{ 0 };
    std::atomic<interfaces::Timestamp> m_lastExecuted{ -1 };
    mutable bool m_heldAfter = false;
};

/** @brief Wait until the execution reaches a state, at most ten seconds. */
bool waitForState(LocalExecution& execution, interfaces::SimulationState state)
{
    const auto until = std::chrono::steady_clock::now() + 10s;
    auto timing = execution.inspectTiming();
    while (timing.state != state && std::chrono::steady_clock::now() < until)
    {
        timing = execution.waitForRunChange(timing, 100ms).getValue();
    }
    return timing.state == state;
}

/** @brief Wait for an endpoint's activation for at most a duration. */
interfaces::Result<interfaces::details::ActivationReply> waitForActivation(interfaces::details::IExecutionEndpoint& endpoint,
                                                                           std::chrono::milliseconds duration)
{
    interfaces::details::ExecutionCallContext wait;
    wait.deadline = std::chrono::steady_clock::now() + duration;
    return endpoint.waitForActivation(wait);
}

/** @brief Whether an endpoint's wait ended with an open activation at a time. */
bool opened(const interfaces::Result<interfaces::details::ActivationReply>& reply, interfaces::Timestamp time)
{
    return reply && reply.getValue().outcome == ActivationOutcome::eActivation && reply.getValue().time == time;
}

/**
 * @brief Whether an endpoint's wait, begun before a resume and without a deadline, stays waiting until the resume and
 * then opens an activation at a time within ten seconds. Only a wake-up can end it, unlike a wait whose deadline checks
 * its condition again. Otherwise stops the run, which ends the wait.
 */
bool opensOnResume(LocalExecution& execution,
                   interfaces::details::IExecutionEndpoint& endpoint,
                   const std::function<void()>& resume,
                   interfaces::Timestamp time)
{
    auto waiting = std::async(std::launch::async, [&endpoint] { return endpoint.waitForActivation({}); });
    if (waiting.wait_for(200ms) != std::future_status::timeout)
    {
        return false;
    }
    resume();
    if (waiting.wait_for(10s) != std::future_status::ready)
    {
        execution.stop();
        return false;
    }
    return opened(waiting.get(), time);
}

/** @brief Releases holds and stops the run when a test ends, so a failed check does not hang it. */
struct ReleaseOnExit
{
    LocalExecution& execution;
    std::vector<Hold*> holds;

    ~ReleaseOnExit()
    {
        for (auto* hold : holds)
        {
            hold->open();
        }
        execution.stop();
    }
};

} // namespace

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("A pause waits for an open initialization, during which the run stays running")
    {
        Hold hold;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        // Declared before the future, whose destruction joins the thread that steps through it.
        std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint;
        std::future<void> stepping;
        ReleaseOnExit releaseOnExit{ *execution, { &hold } };
        // Pauses with the initialization open, then checks how the pause ends; called from each kind of initialization
        // below, so that its subcases nest in each.
        const auto check = [&]
        {
            REQUIRE(execution->start(std::nullopt));
            REQUIRE(hold.waitEntered());
            REQUIRE(execution->pause());
            const auto pausing = execution->inspectTiming();
            CHECK_EQ(pausing.state, interfaces::SimulationState::eRunning);
            CHECK(pausing.activeTarget == std::optional<interfaces::Timestamp>{ pausing.currentTime });
            // Still pausing well after the pause.
            CHECK_EQ(execution->waitForRunChange(pausing, 200ms).getValue().state, interfaces::SimulationState::eRunning);

            SUBCASE("the initialization ends, and the pause settles")
            {
                hold.open();
                REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
                CHECK_FALSE(execution->inspectTiming().activeTarget.has_value());
            }
            SUBCASE("a start resumes the run, which runs past the initialization once it ends")
            {
                // Bounded, so the run cannot pass its stop before this checks it.
                const auto started = execution->start(20ns);
                REQUIRE(started);
                CHECK(started.getValue() == std::optional<interfaces::Timestamp>{ 20 });
                hold.open();
                REQUIRE(execution->waitForTarget(20));
                CHECK_EQ(execution->getState(), interfaces::SimulationState::ePaused);
                CHECK_EQ(execution->getCurrentTime(), 20);
            }
            SUBCASE("a stop ends the run while it waits")
            {
                execution->stop();
                CHECK_EQ(execution->getState(), interfaces::SimulationState::eCompleted);
            }
            SUBCASE("a close completes once the initialization ends")
            {
                auto closed = std::async(std::launch::async, [&] { return execution->close(true).hasValue(); });
                hold.open();
                REQUIRE_EQ(closed.wait_for(10s), std::future_status::ready);
                CHECK(closed.get());
            }
        };
        SUBCASE("a host-driven participant's initialization")
        {
            REQUIRE(execution->attach("timed", std::make_shared<HeldInitialization>(hold), 1));
            check();
        }
        SUBCASE("an application participant's initialization activation")
        {
            REQUIRE(execution->attach("application", false, 1, {}, true));
            auto bound = execution->bind({ "application", interfaces::RationalRate{ 100000000, 1 } });
            REQUIRE(bound);
            endpoint = bound.getValue();
            stepping = std::async(
                std::launch::async,
                [&hold, endpoint]
                {
                    // The first wait returns the initialization activation without a step write.
                    auto reply = endpoint->waitForActivation({});
                    if (!opened(reply, interfaces::details::progression::g_kInitializationTimeNs))
                    {
                        return;
                    }
                    hold.wait();
                    for (interfaces::Timestamp time = 0;; time += 10)
                    {
                        if (!endpoint->write({ time, {}, {} }, {}) || !opened(endpoint->waitForActivation({}), time))
                        {
                            return;
                        }
                    }
                });
            check();
        }
    }

    TEST_CASE("With no activation open, a pause or a run target at the current time pauses before it returns")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        // An application participant that never steps holds startup, so the run keeps running with nothing open.
        REQUIRE(execution->attach("view", false, 1, {}));
        ReleaseOnExit releaseOnExit{ *execution, {} };
        REQUIRE(execution->start(std::nullopt));
        SUBCASE("a pause")
        {
            REQUIRE(execution->pause());
        }
        SUBCASE("a run target at the current time")
        {
            const auto stopsAt = execution->runUntil(execution->getCurrentTime());
            REQUIRE(stopsAt);
            CHECK(stopsAt.getValue() == std::optional<interfaces::Timestamp>{ 0 });
        }
        CHECK_EQ(execution->getState(), interfaces::SimulationState::ePaused);
    }

    TEST_CASE("A pause waits for a native activation open at time zero")
    {
        Hold atZero;
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 60s, 15s);
        REQUIRE(execution->create());
        auto native = std::make_shared<HeldNative>();
        native->inActivation = &atZero;
        REQUIRE(execution->attach("native", native, 1));
        ReleaseOnExit releaseOnExit{ *execution, { &atZero } };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(atZero.waitEntered());
        REQUIRE(execution->pause());
        const auto pausing = execution->inspectTiming();
        CHECK_EQ(pausing.state, interfaces::SimulationState::eRunning);
        CHECK_EQ(execution->waitForRunChange(pausing, 200ms).getValue().state, interfaces::SimulationState::eRunning);
        atZero.open();
        REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
        CHECK_EQ(execution->getCurrentTime(), 0);
    }

    TEST_CASE("An initialization activation admitted but not opened does not hold up a pause, and opens at the next start")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("application", false, 1, {}, true));
        auto bound = execution->bind({ "application", interfaces::RationalRate{ 100000000, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        ReleaseOnExit releaseOnExit{ *execution, {} };
        REQUIRE(execution->start(std::nullopt));
        // Nothing reports the admission; allow ample time so the initialization activation is admitted. The view does
        // not wait for it yet, so it is not opened.
        std::this_thread::sleep_for(200ms);
        REQUIRE(execution->pause());
        CHECK_EQ(execution->getState(), interfaces::SimulationState::ePaused);
        // Once paused, nothing opens until the next start.
        CHECK(opensOnResume(
            *execution, *endpoint, [&] { REQUIRE(execution->start(std::nullopt)); },
            interfaces::details::progression::g_kInitializationTimeNs));
    }

    TEST_CASE("Bounded waits complete when a pause that waited for an activation settles, or when a resume settles it")
    {
        Hold atZero;
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 60s, 15s);
        REQUIRE(execution->create());
        auto native = std::make_shared<HeldNative>();
        native->inActivation = &atZero;
        REQUIRE(execution->attach("native", native, 1));
        std::future<bool> waited;
        std::promise<bool> completed;
        std::unique_ptr<interfaces::IWaitHandle> handle;
        ReleaseOnExit releaseOnExit{ *execution, { &atZero } };
        // The run to 1000 waits for the activation at time zero, which the hold keeps open, and the pause replaces that
        // target. Called from each kind of wait below, so that its subcases nest in each.
        const auto pauseAndResume = [&]
        {
            REQUIRE(atZero.waitEntered());
            REQUIRE(execution->pause());
            REQUIRE_EQ(execution->getState(), interfaces::SimulationState::eRunning);
            // The pause replaced the target, but holds its waiter until it settles.
            CHECK_EQ(waited.wait_for(200ms), std::future_status::timeout);

            SUBCASE("the activation ends and the pause settles")
            {
                atZero.open();
                REQUIRE_EQ(waited.wait_for(10s), std::future_status::ready);
                CHECK(waited.get());
                CHECK(waitForState(*execution, interfaces::SimulationState::ePaused));
            }
            SUBCASE("a start resumes the run before the activation ends")
            {
                REQUIRE(execution->start(std::nullopt));
                REQUIRE_EQ(waited.wait_for(10s), std::future_status::ready);
                CHECK(waited.get());
            }
            SUBCASE("a run target past the current time resumes the run before the activation ends")
            {
                REQUIRE(execution->runUntil(std::nullopt));
                REQUIRE_EQ(waited.wait_for(10s), std::future_status::ready);
                CHECK(waited.get());
            }
            SUBCASE("the replaced target set again resumes the run, and the wait lasts until it is reached")
            {
                REQUIRE(execution->runUntil(1000));
                CHECK_EQ(waited.wait_for(200ms), std::future_status::timeout);
                atZero.open();
                REQUIRE_EQ(waited.wait_for(10s), std::future_status::ready);
                CHECK(waited.get());
                CHECK_EQ(execution->getCurrentTime(), 1000);
            }
        };
        SUBCASE("a blocking wait")
        {
            REQUIRE(execution->startTo(1000));
            waited = std::async(std::launch::async, [&] { return execution->waitForTarget(1000).hasValue(); });
            pauseAndResume();
        }
        SUBCASE("a completion")
        {
            auto waiting = execution->stepToAsync(
                1000, [&completed](interfaces::Result<void> outcome) { completed.set_value(outcome.hasValue()); });
            REQUIRE(waiting);
            handle = std::move(waiting.getValue());
            waited = completed.get_future();
            pauseAndResume();
        }
    }

    TEST_CASE("Once paused, the next startup initialization begins only at the next start")
    {
        Hold first;
        Hold next;
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 60s, 15s);
        REQUIRE(execution->create());
        auto native = std::make_shared<HeldNative>();
        native->initialization = &first;
        // The native participant raises the floor itself as its initialization ends, so the next participant's turn
        // comes as the pause settles.
        REQUIRE(execution->attach("native", native, 1));
        REQUIRE(execution->attach("timed", std::make_shared<HeldInitialization>(next), 2));
        ReleaseOnExit releaseOnExit{ *execution, { &first, &next } };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(first.waitEntered());
        REQUIRE(execution->pause());
        CHECK_EQ(execution->getState(), interfaces::SimulationState::eRunning);
        auto nextEntered = next.entered.get_future();
        first.open();
        REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
        CHECK_EQ(nextEntered.wait_for(200ms), std::future_status::timeout);
        REQUIRE(execution->start(std::nullopt));
        CHECK_EQ(nextEntered.wait_for(10s), std::future_status::ready);
    }

    TEST_CASE("A pause waiting for an initialization that never ends fails the run at the startup timeout")
    {
        Hold hold;
        auto execution = makeExecution(std::make_shared<FakeStore>(), 300ms, 15s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("timed", std::make_shared<HeldInitialization>(hold), 1));
        ReleaseOnExit releaseOnExit{ *execution, { &hold } };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(hold.waitEntered());
        REQUIRE(execution->pause());
        REQUIRE(waitForState(*execution, interfaces::SimulationState::eFailed));
        const auto failure = execution->inspectTiming().failure;
        REQUIRE(failure);
        CHECK_EQ(failure->code, interfaces::StatusCode::eTimeout);
        // The close joins the participant's worker, which the hold keeps.
        auto closed = std::async(std::launch::async, [&] { return execution->close(true); });
        hold.open();
        REQUIRE_EQ(closed.wait_for(10s), std::future_status::ready);
        static_cast<void>(closed.get());
    }

    TEST_CASE("While a pause waits, an activation admitted before it does not open, and a removal withdraws it")
    {
        Hold afterFirst;
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 60s, 15s);
        REQUIRE(execution->create());
        // The native participant raises the floor past its output at time zero and stays in that activation until its
        // next request returns, so the application participant after it is admitted while it is still open.
        auto native = std::make_shared<HeldNative>();
        native->afterActivation = &afterFirst;
        REQUIRE(execution->attach("native", native, 1));
        REQUIRE(execution->attach("application", false, 2, {}));
        auto bound = execution->bind({ "application", interfaces::RationalRate{ 100000000, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        ReleaseOnExit releaseOnExit{ *execution, { &afterFirst } };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(afterFirst.waitEntered());
        // Nothing reports the admission; allow ample time for it.
        std::this_thread::sleep_for(200ms);
        REQUIRE(execution->pause());
        REQUIRE_EQ(execution->getState(), interfaces::SimulationState::eRunning);

        SUBCASE("the admitted activation opens only once the run runs again")
        {
            const auto pausing = waitForActivation(*endpoint, 200ms);
            REQUIRE(pausing);
            CHECK_EQ(pausing.getValue().outcome, ActivationOutcome::eNotReady);
            afterFirst.open();
            REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
            CHECK(opensOnResume(
                *execution, *endpoint, [&] { REQUIRE(execution->start(std::nullopt)); }, 0));
        }
        SUBCASE("a removal waits for the pause, which withdraws the admitted activation")
        {
            auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("application"); });
            CHECK_EQ(removal.wait_for(200ms), std::future_status::timeout);
            afterFirst.open();
            CHECK_EQ(removal.wait_for(10s), std::future_status::ready);
            // If the withdrawal regresses, stopping makes the future finish so this test reports instead of hanging.
            if (removal.wait_for(0s) != std::future_status::ready)
            {
                execution->stop();
            }
            CHECK(removal.get());
            CHECK_EQ(execution->getState(), interfaces::SimulationState::ePaused);
            CHECK_FALSE(waitForActivation(*endpoint, 200ms).hasValue());
        }
    }

    TEST_CASE("A pause between the positions of a time step finishes that step, then pauses")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        std::vector<std::shared_ptr<interfaces::details::IExecutionEndpoint>> endpoints;
        for (const auto& [identity, position] :
             std::vector<std::pair<std::string, uint32_t>>{ { "first", 1 }, { "second", 2 } })
        {
            REQUIRE(execution->attach(identity, false, position, {}));
            auto bound = execution->bind({ identity, interfaces::RationalRate{ 100000000, 1 } });
            REQUIRE(bound);
            endpoints.push_back(bound.getValue());
            REQUIRE(endpoints.back()->write({ 0, {}, {} }, {}));
        }
        auto& first = *endpoints[0];
        auto& second = *endpoints[1];
        ReleaseOnExit releaseOnExit{ *execution, {} };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(opened(waitForActivation(first, 10s), 0));
        REQUIRE(first.write({ 10, {}, {} }, {}));
        REQUIRE(opened(waitForActivation(second, 10s), 0));
        REQUIRE(second.write({ 10, {}, {} }, {}));
        REQUIRE(opened(waitForActivation(first, 10s), 10));
        // The floor is inside time step 10, so the run stops at its end rather than at the confirmed time.
        SUBCASE("a pause")
        {
            REQUIRE(execution->pause());
        }
        SUBCASE("a run target at the current time")
        {
            const auto stopsAt = execution->runUntil(execution->getCurrentTime());
            REQUIRE(stopsAt);
            CHECK(stopsAt.getValue() == std::optional<interfaces::Timestamp>{ 10 });
        }
        const auto pausing = execution->inspectTiming();
        CHECK_EQ(pausing.state, interfaces::SimulationState::eRunning);
        CHECK(pausing.activeTarget == std::optional<interfaces::Timestamp>{ 10 });
        CHECK_LT(pausing.currentTime, 10);
        REQUIRE(first.write({ 20, {}, {} }, {}));
        // The rest of the step still runs, and the run reads paused only once it ends.
        REQUIRE(opened(waitForActivation(second, 10s), 10));
        CHECK_EQ(execution->waitForRunChange(execution->inspectTiming(), 200ms).getValue().state,
                 interfaces::SimulationState::eRunning);
        REQUIRE(second.write({ 20, {}, {} }, {}));
        REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
        CHECK_EQ(execution->getCurrentTime(), 10);
        const auto paused = waitForActivation(first, 200ms);
        REQUIRE(paused);
        CHECK_EQ(paused.getValue().outcome, ActivationOutcome::eNotReady);
    }

    TEST_CASE("A bounded stop after time zero reads paused only once a native activation up to it has closed")
    {
        Hold hold;
        auto store = std::make_shared<FakeStore>();
        store->setNative(true);
        auto execution = makeExecution(store, 60s, 15s);
        REQUIRE(execution->create());
        auto native = std::make_shared<HeldNative>();
        native->holdAt = 10;
        ReleaseOnExit releaseOnExit{ *execution, { &hold } };
        SUBCASE("the target of a bounded run, reached while the activation is between its seal and its next request")
        {
            native->afterActivation = &hold;
            REQUIRE(execution->attach("native", native, 1));
            REQUIRE(execution->startTo(10));
            REQUIRE(hold.waitEntered());
        }
        SUBCASE("the stop a pause sets inside the activation's time step")
        {
            native->inActivation = &hold;
            REQUIRE(execution->attach("native", native, 1));
            REQUIRE(execution->start(std::nullopt));
            REQUIRE(hold.waitEntered());
            REQUIRE(execution->pause());
            CHECK(execution->inspectTiming().activeTarget == std::optional<interfaces::Timestamp>{ 10 });
        }
        const auto held = execution->inspectTiming();
        CHECK_EQ(held.state, interfaces::SimulationState::eRunning);
        CHECK_LT(held.currentTime, 10);
        CHECK_EQ(execution->waitForRunChange(held, 200ms).getValue().state, interfaces::SimulationState::eRunning);
        hold.open();
        REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
        CHECK_EQ(execution->getCurrentTime(), 10);
        // Nothing past the stop was opened.
        CHECK_EQ(native->lastExecuted(), 10);
    }

    TEST_CASE("A pause after time zero reads paused only once a host-driven activation up to its stop has closed")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        auto gate = std::make_shared<Gate>();
        REQUIRE(execution->attach("gate", gate, 1));
        struct ReleaseGate
        {
            Gate& gate;
            LocalExecution& execution;
            bool released = false;
            void release()
            {
                if (!std::exchange(released, true))
                {
                    gate.released.set_value();
                }
            }
            ~ReleaseGate()
            {
                release();
                execution.stop();
            }
        } releaseGate{ *gate, *execution };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(gate->entered.get_future().wait_for(10s) == std::future_status::ready);
        REQUIRE(execution->pause());
        const auto held = execution->inspectTiming();
        CHECK_EQ(held.state, interfaces::SimulationState::eRunning);
        CHECK(held.activeTarget == std::optional<interfaces::Timestamp>{ 10 });
        CHECK_EQ(execution->waitForRunChange(held, 200ms).getValue().state, interfaces::SimulationState::eRunning);
        releaseGate.release();
        REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
        CHECK_EQ(execution->getCurrentTime(), 10);
        // Close joins the worker, so the activations are read after it.
        REQUIRE(execution->close(true));
        REQUIRE_FALSE(gate->activations.empty());
        CHECK_EQ(gate->activations.back().time, 10);
    }

    TEST_CASE("A pause after time zero waits for a removed participant's open activation, and the removal completes")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", false, 1, {}));
        auto bound = execution->bind({ "view", interfaces::RationalRate{ 100000000, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        ReleaseOnExit releaseOnExit{ *execution, {} };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(opened(waitForActivation(*endpoint, 10s), 0));
        REQUIRE(endpoint->write({ 10, {}, {} }, {}));
        REQUIRE(opened(waitForActivation(*endpoint, 10s), 10));
        auto removal = std::async(std::launch::async, [&] { return execution->removeParticipant("view"); });
        REQUIRE(execution->pause());
        const auto held = execution->inspectTiming();
        CHECK_EQ(held.state, interfaces::SimulationState::eRunning);
        CHECK(held.activeTarget == std::optional<interfaces::Timestamp>{ 10 });
        CHECK_EQ(removal.wait_for(200ms), std::future_status::timeout);
        CHECK_EQ(execution->getState(), interfaces::SimulationState::eRunning);
        REQUIRE(endpoint->write({ 20, {}, {} }, {}));
        CHECK_EQ(removal.wait_for(10s), std::future_status::ready);
        // If the removal never ends, stopping makes the future finish so this test reports instead of hanging.
        if (removal.wait_for(0s) != std::future_status::ready)
        {
            execution->stop();
        }
        CHECK(removal.get());
        REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
        CHECK_EQ(execution->getCurrentTime(), 10);
    }

    TEST_CASE("A stop or a failure while an activation is open ends the run without reading paused")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("view", false, 1, {}));
        auto bound = execution->bind({ "view", interfaces::RationalRate{ 100000000, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        ReleaseOnExit releaseOnExit{ *execution, {} };
        REQUIRE(execution->start(std::nullopt));
        REQUIRE(opened(waitForActivation(*endpoint, 10s), 0));
        REQUIRE(endpoint->write({ 10, {}, {} }, {}));
        REQUIRE(opened(waitForActivation(*endpoint, 10s), 10));
        // Ends the run with the activation at 10 open; called from each run state below, so that its subcases nest.
        const auto end = [&]
        {
            auto expected = interfaces::SimulationState::eCompleted;
            SUBCASE("a stop")
            {
                execution->stop();
            }
            SUBCASE("a failure")
            {
                expected = interfaces::SimulationState::eFailed;
                execution->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "broke", {} });
            }
            CHECK_EQ(execution->getState(), expected);
            // The activation's end does not settle a pause once the run has ended.
            static_cast<void>(endpoint->write({ 20, {}, {} }, {}));
            CHECK_EQ(execution->waitForRunChange(execution->inspectTiming(), 200ms).getValue().state, expected);
        };
        SUBCASE("while running")
        {
            end();
        }
        SUBCASE("while a pause waits for the activation")
        {
            REQUIRE(execution->pause());
            REQUIRE_EQ(execution->getState(), interfaces::SimulationState::eRunning);
            end();
        }
    }

    TEST_CASE("A pause during an activation without an output slot keeps the output grid")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 60s, 15s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("producer", false, 1, {}, false, interfaces::RationalRate{ 30, 1 }));
        auto bound = execution->bind({ "producer", interfaces::RationalRate{ 120, 1 } });
        REQUIRE(bound);
        auto endpoint = bound.getValue();
        ReleaseOnExit releaseOnExit{ *execution, {} };
        REQUIRE(endpoint->write({ 0, {}, {} }, {}));
        REQUIRE(execution->start(std::nullopt));
        const std::vector<std::pair<interfaces::Timestamp, bool>> grid{
            { 0, true }, { 8'333'333, false }, { 16'666'667, false }, { 25'000'000, false }, { 33'333'333, true }
        };
        for (std::size_t index = 0; index < grid.size(); ++index)
        {
            const auto [time, due] = grid[index];
            if (index)
            {
                REQUIRE(endpoint->write({ time, {}, {} }, {}));
            }
            REQUIRE(opened(waitForActivation(*endpoint, 10s), time));
            CHECK(endpoint->getOutputTime() == (due ? std::optional{ time } : std::nullopt));
            if (time == 8'333'333)
            {
                // Paused while this activation, which has no output slot, is open; nothing is admitted until the run
                // resumes, so the grid continues where it was.
                REQUIRE(execution->pause());
                REQUIRE(endpoint->write({ grid[index + 1].first, {}, {} }, {}));
                REQUIRE(waitForState(*execution, interfaces::SimulationState::ePaused));
                const auto paused = waitForActivation(*endpoint, 200ms);
                REQUIRE(paused);
                CHECK_EQ(paused.getValue().outcome, ActivationOutcome::eNotReady);
                REQUIRE(execution->start(std::nullopt));
                REQUIRE(opened(waitForActivation(*endpoint, 10s), grid[index + 1].first));
                CHECK_FALSE(endpoint->getOutputTime().has_value());
                ++index;
            }
        }
    }
}
