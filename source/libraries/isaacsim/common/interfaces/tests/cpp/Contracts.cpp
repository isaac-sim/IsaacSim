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
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/IRendererSelection.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <utility>

using namespace isaacsim::common::interfaces;

TEST_CASE("Renderer selection defaults to an explicit unsupported result")
{
    IRendererSelection renderer;
    CHECK_FALSE(renderer.supportsSelectionOutline());
    const auto selected = renderer.setSelectionOutline({ "/World/Cube" });
    REQUIRE_FALSE(selected);
    CHECK(selected.getError().code == StatusCode::eNotSupported);
    CHECK_FALSE(renderer.setSelectionOutline({}));
}

namespace
{

/**
 * @brief Participant that activates every 10 nanoseconds and records the last activation.
 */
class FakeParticipant final : public IViewParticipant
{
public:
    Result<void> initialize(std::shared_ptr<ISimulationView> view) override
    {
        m_initialized = true;
        m_view = std::move(view);
        return {};
    }

    Result<Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    Result<bool> execute(const ParticipantActivation& activation) override
    {
        if (!m_initialized)
        {
            return Unexpected(Status{ StatusCode::ePreconditionFailed, "not initialized" });
        }
        m_elapsed = activation.elapsed;
        m_next = activation.time + 10;
        return true;
    }

    Result<void> close() override
    {
        m_initialized = false;
        return {};
    }

    Duration getElapsed() const
    {
        return m_elapsed;
    }

private:
    bool m_initialized = false;
    std::shared_ptr<ISimulationView> m_view;
    Timestamp m_next = 0;
    Duration m_elapsed{ 0 };
};

/**
 * @brief Wait handle that counts cancellations.
 */
class FakeWaitHandle final : public IWaitHandle
{
public:
    explicit FakeWaitHandle(int& cancellations) : m_cancellations(cancellations)
    {
    }

    ~FakeWaitHandle() override
    {
        cancel();
    }

    void cancel() noexcept override
    {
        ++m_cancellations;
    }

private:
    int& m_cancellations;
};

/**
 * @brief Control that completes every run immediately at its target.
 */
class FakeSimulationControl final : public ISimulationControl
{
public:
    Result<SimulationTiming> inspectTiming() const override
    {
        SimulationTiming timing;
        timing.state = SimulationState::ePaused;
        timing.currentTime = m_time;
        timing.nextInputTime = m_time;
        return timing;
    }

    Result<void> stepTo(Timestamp target) override
    {
        if (target <= m_time)
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument, "target is not in the future" });
        }
        m_time = target;
        return {};
    }

    Result<std::unique_ptr<IWaitHandle>> stepToAsync(Timestamp target, std::function<void(Result<void>)> completion) override
    {
        Result<void> outcome = stepTo(target);
        if (!outcome.hasValue())
        {
            return Unexpected(std::move(outcome.getError()));
        }
        completion(std::move(outcome));
        return std::unique_ptr<IWaitHandle>(std::make_unique<FakeWaitHandle>(m_cancellations));
    }

    Result<std::optional<Timestamp>> runUntil(std::optional<Timestamp> target) override
    {
        if (!target)
        {
            return std::optional<Timestamp>{};
        }
        auto stepped = stepTo(*target);
        if (!stepped.hasValue())
        {
            return Unexpected(std::move(stepped.getError()));
        }
        return target;
    }

    Result<void> pause() override
    {
        return {};
    }

    /** @brief Every run completes at once, so the run has changed by the time a caller waits, or never will. */
    Result<SimulationTiming> waitForRunChange(const SimulationTiming& /*seen*/, Duration /*timeout*/) override
    {
        return inspectTiming();
    }

    int getCancellations() const
    {
        return m_cancellations;
    }

private:
    Timestamp m_time = 0;
    int m_cancellations = 0;
};

} // namespace

TEST_SUITE("Contracts")
{
    TEST_CASE("Simulation timing defaults to a created simulation at time zero")
    {
        const SimulationTiming timing;
        CHECK_EQ(timing.state, SimulationState::eCreated);
        CHECK_EQ(timing.currentTime, 0);
        CHECK_FALSE(timing.activeTarget.has_value());
        CHECK_FALSE(timing.nextInputTime.has_value());
        CHECK_FALSE(timing.failure.has_value());
    }

    TEST_CASE("Participant activation defaults to time zero with no elapsed time")
    {
        const ParticipantActivation activation;
        CHECK_EQ(activation.time, 0);
        CHECK_EQ(activation.elapsed.count(), 0);
    }

    TEST_CASE("A participant is driven through the interface")
    {
        FakeParticipant participant;
        IViewParticipant& contract = participant;

        CHECK_FALSE(contract.execute(ParticipantActivation{}).hasValue());
        REQUIRE(contract.initialize(nullptr).hasValue());

        const Result<Timestamp> first = contract.getNextActivationTime();
        REQUIRE(first.hasValue());
        CHECK_EQ(first.getValue(), 0);

        const Result<bool> output = contract.execute(ParticipantActivation{ 0, Duration(0) });
        REQUIRE(output.hasValue());
        CHECK(output.getValue());
        CHECK_EQ(contract.getNextActivationTime().getValue(), 10);

        REQUIRE(contract.execute(ParticipantActivation{ 10, Duration(10) }).hasValue());
        CHECK_EQ(participant.getElapsed().count(), 10);
        CHECK(contract.close().hasValue());
    }

    TEST_CASE("A simulation is controlled through the interface")
    {
        FakeSimulationControl control;
        ISimulationControl& contract = control;

        REQUIRE(contract.stepTo(5).hasValue());
        const Result<SimulationTiming> timing = contract.inspectTiming();
        REQUIRE(timing.hasValue());
        CHECK_EQ(timing.getValue().currentTime, 5);
        CHECK_EQ(timing.getValue().state, SimulationState::ePaused);

        const Result<void> stale = contract.stepTo(5);
        REQUIRE_FALSE(stale.hasValue());
        CHECK_EQ(stale.getError().code, StatusCode::eInvalidArgument);

        std::optional<bool> completed;
        Result<std::unique_ptr<IWaitHandle>> handle =
            contract.stepToAsync(8, [&completed](Result<void> outcome) { completed = outcome.hasValue(); });
        REQUIRE(handle.hasValue());
        REQUIRE(completed.has_value());
        CHECK(*completed);
        handle.getValue()->cancel();
        CHECK_EQ(control.getCancellations(), 1);
        handle.getValue().reset();
        CHECK_EQ(control.getCancellations(), 2);

        const Result<std::optional<Timestamp>> ran = contract.runUntil(12);
        REQUIRE(ran.hasValue());
        CHECK_EQ(ran.getValue(), std::optional<Timestamp>(12));
        CHECK_EQ(contract.runUntil(12).getError().code, StatusCode::eInvalidArgument);
        CHECK(contract.pause().hasValue());
        const Result<SimulationTiming> waited =
            contract.waitForRunChange(contract.inspectTiming().getValue(), Duration(1));
        REQUIRE(waited.hasValue());
        CHECK_EQ(waited.getValue().currentTime, 12);

        // A wait as long as a Duration allows ends a century from now: later than any run, earlier than an overflow.
        const auto century = details::saturatedDeadline(Duration::max());
        CHECK(century > std::chrono::steady_clock::now() + std::chrono::hours(24 * 365 * 99));
        CHECK(century < std::chrono::steady_clock::time_point::max());
        // A negative wait ends now: its deadline lies between the times read around it.
        const auto before = std::chrono::steady_clock::now();
        const auto ended = details::saturatedDeadline(Duration::min());
        CHECK(ended >= before);
        CHECK(ended <= std::chrono::steady_clock::now());
        const auto soon = details::saturatedDeadline(Duration(1'000'000'000));
        CHECK(soon > std::chrono::steady_clock::now());
        CHECK(soon < std::chrono::steady_clock::now() + std::chrono::seconds(2));

        // A change of the run: its state, its target, a failure, or the time of a run that is not running.
        SimulationTiming paused;
        paused.state = SimulationState::ePaused;
        paused.currentTime = 5;
        SimulationTiming next = paused;
        next.nextInputTime = 9;
        CHECK_FALSE(isRunChange(paused, next));
        next.currentTime = 6;
        CHECK(isRunChange(paused, next));
        next = paused;
        next.state = SimulationState::eRunning;
        CHECK(isRunChange(paused, next));
        SimulationTiming running = next;
        next.currentTime = 50;
        CHECK_FALSE(isRunChange(running, next));
        next.activeTarget = 100;
        CHECK(isRunChange(running, next));
        next = running;
        next.failure = Status{ StatusCode::eInternalError, "broke", {} };
        CHECK(isRunChange(running, next));

        const Result<std::unique_ptr<IWaitHandle>> rejected = contract.stepToAsync(8, [](Result<void>) {});
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError().code, StatusCode::eInvalidArgument);
    }
}
