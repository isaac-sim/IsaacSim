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

#include "isaacsim/simulation/Simulation.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/details/ActivationDeadline.hpp>
#include <isaacsim/simulation/details/ExecutionControl.hpp>

#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>

using namespace std::chrono_literals;
namespace interfaces = isaacsim::common::interfaces;

using isaacsim::simulation::details::ActivationDeadline;
using isaacsim::simulation::details::ExecutionControl;

namespace
{
/** @brief Stop control waits before test futures join, including assertion failures. */
struct StopBeforeJoin
{
    ExecutionControl& control;
    ~StopBeforeJoin()
    {
        control.stop();
    }
};

/** @brief Bound test synchronization independently of the runtime's longer startup timeout. */
bool waitRunning(ExecutionControl& control)
{
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    auto timing = control.inspectTiming();
    while (timing.state != interfaces::SimulationState::eRunning && std::chrono::steady_clock::now() < deadline)
    {
        timing = control.waitForRunChange(timing, 100ms);
    }
    return timing.state == interfaces::SimulationState::eRunning;
}

/** @brief Wait for the run to fail, which a timeout does; return the failure, or none after two seconds. */
std::optional<interfaces::Status> waitForFailure(ExecutionControl& control)
{
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    auto timing = control.inspectTiming();
    while (!timing.failure && std::chrono::steady_clock::now() < deadline)
    {
        timing = control.waitForRunChange(timing, 100ms);
    }
    return timing.failure;
}

/**
 * @brief Report whether the run goes the given time without failing.
 * @details A timeout that should not fire can only be shown not to by waiting past it; the wait ends early if the run
 * fails.
 */
bool holdsWithoutFailure(ExecutionControl& control, interfaces::Duration duration)
{
    const auto until = std::chrono::steady_clock::now() + duration;
    auto timing = control.inspectTiming();
    while (!timing.failure && std::chrono::steady_clock::now() < until)
    {
        timing = control.waitForRunChange(
            timing, std::chrono::duration_cast<interfaces::Duration>(until - std::chrono::steady_clock::now()));
    }
    return !timing.failure;
}
} // namespace

TEST_SUITE("Orchestration.ExecutionControl")
{
    TEST_CASE("deferred startup charges only time after its own turn begins")
    {
        ExecutionControl control(50ms, 1s);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("deferred", true));
        REQUIRE(control.attach("immediate"));
        CHECK_FALSE(control.beginStartup("deferred"));
        REQUIRE(control.confirmInitialProgress("immediate"));
        REQUIRE(control.play());
        StopBeforeJoin cleanup{ control };
        CHECK(holdsWithoutFailure(control, 150ms));
        auto unknown = control.beginStartup("unknown");
        REQUIRE_FALSE(unknown);
        CHECK(unknown.getError().code == interfaces::StatusCode::eNotFound);
        auto immediate = control.beginStartup("immediate");
        REQUIRE_FALSE(immediate);
        CHECK(immediate.getError().code == interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(control.beginStartup("deferred"));
        CHECK_FALSE(control.beginStartup("deferred"));
        const auto failure = waitForFailure(control);
        REQUIRE(failure);
        CHECK(failure->code == interfaces::StatusCode::eTimeout);
        CHECK(failure->message == "Participant 'deferred' did not declare initial progress");
    }

    TEST_CASE("pending dynamic registration has no deadline and does not reopen the startup barrier")
    {
        ExecutionControl control(50ms, 2s);
        REQUIRE(control.finishCreation());
        CHECK_FALSE(control.attachDynamic("too_early"));
        REQUIRE(control.attach("physics"));
        REQUIRE(control.confirmInitialProgress("physics"));
        REQUIRE(control.play());
        StopBeforeJoin cleanup{ control };
        REQUIRE(control.attachDynamic("controller"));
        CHECK(holdsWithoutFailure(control, 100ms));
        CHECK_FALSE(control.beginStartup("controller"));
        CHECK_FALSE(control.attachDynamic("controller"));
        CHECK_FALSE(control.attachDynamic("invalid/name/"));
        CHECK(control.waitForStartup().getValue());
        REQUIRE(control.confirmProgress(1));
        auto undeclared = control.activationReady("controller");
        REQUIRE_FALSE(undeclared);
        CHECK(undeclared.getError().code == interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(control.activationReady("physics"));
        REQUIRE(control.activationCompleted("physics"));
        REQUIRE(control.confirmInitialProgress("controller"));
        REQUIRE(control.activationReady("controller"));
        CHECK_FALSE(control.detach("controller"));
        REQUIRE(control.activationCompleted("controller"));
        REQUIRE(control.detach("controller"));
        auto removed = control.activationReady("controller");
        REQUIRE_FALSE(removed);
        CHECK(removed.getError().code == interfaces::StatusCode::eNotFound);
        REQUIRE(control.confirmProgress(2));
    }

    TEST_CASE("removing an initializing dynamic participant cancels its startup timeout")
    {
        ExecutionControl control(50ms, 2s);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        REQUIRE(control.confirmInitialProgress("physics"));
        REQUIRE(control.play());
        StopBeforeJoin cleanup{ control };
        REQUIRE(control.attachDynamic("controller", true));
        REQUIRE(control.beginStartup("controller"));
        REQUIRE(control.detach("controller"));
        auto unknown = control.detach("controller");
        REQUIRE_FALSE(unknown);
        CHECK(unknown.getError().code == interfaces::StatusCode::eNotFound);
        CHECK(holdsWithoutFailure(control, 100ms));
        REQUIRE(control.activationReady("physics"));
        REQUIRE(control.activationCompleted("physics"));
        REQUIRE(control.confirmProgress(1));
    }

    TEST_CASE("dynamic participant activation uses the current running timeout clock")
    {
        ExecutionControl control(2s, 50ms);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        REQUIRE(control.confirmInitialProgress("physics"));
        REQUIRE(control.play());
        StopBeforeJoin cleanup{ control };
        REQUIRE(control.attachDynamic("controller"));
        REQUIRE(control.confirmInitialProgress("controller"));
        REQUIRE(control.activationReady("controller"));
        const auto failure = waitForFailure(control);
        REQUIRE(failure);
        CHECK(failure->code == interfaces::StatusCode::eTimeout);
        CHECK(failure->message == "Participant 'controller' did not complete its activation");
    }

    TEST_CASE("dynamic initialization timeout begins explicitly and charges running time")
    {
        ExecutionControl control(50ms, 2s);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        REQUIRE(control.confirmInitialProgress("physics"));
        REQUIRE(control.startRun(interfaces::Duration(1)));
        REQUIRE(control.confirmProgress(1));
        REQUIRE(control.getState() == interfaces::SimulationState::ePaused);
        REQUIRE(control.attachDynamic("controller", true));
        REQUIRE(control.beginStartup("controller"));
        StopBeforeJoin cleanup{ control };
        CHECK(holdsWithoutFailure(control, 100ms));
        REQUIRE(control.play());
        const auto failure = waitForFailure(control);
        REQUIRE(failure);
        CHECK(failure->code == interfaces::StatusCode::eTimeout);
        CHECK(failure->message == "Participant 'controller' did not declare initial progress");
        auto afterFailure = control.detach("controller");
        REQUIRE_FALSE(afterFailure);
        CHECK(afterFailure.getError().code == interfaces::StatusCode::eTimeout);
    }

    TEST_CASE("participant identities follow the progression protocol's name grammar")
    {
        for (const auto* valid : { "physics", "_hidden", "robot/arm_1", "a/b/c", "Viewer_Control2" })
        {
            CAPTURE(valid);
            CHECK(ExecutionControl::isValidParticipantName(valid));
        }
        for (const auto* invalid :
             { "", "viewer-control", "1physics", "a//b", "/a", "a/", "a/1b", "remote:host", "a b", "__oip", "__cp" })
        {
            CAPTURE(invalid);
            CHECK_FALSE(ExecutionControl::isValidParticipantName(invalid));
        }
        // Reserved names are reserved whole: a longer name that starts with one is an ordinary identifier.
        CHECK(ExecutionControl::isValidParticipantName("__cp_helper"));
        ExecutionControl control(2s, 2s);
        REQUIRE(control.finishCreation());
        const auto refused = control.attach("viewer-control");
        REQUIRE_FALSE(refused);
        CHECK(refused.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(control.attach("viewer_control"));
    }

    TEST_CASE("startup has a separate sixty second default")
    {
        ActivationDeadline startup(isaacsim::simulation::g_kDefaultStartupTimeout);
        ActivationDeadline activation(isaacsim::simulation::g_kDefaultActivationTimeout);
        const ActivationDeadline::TimePoint now{};
        startup.begin(now);
        activation.begin(now);
        startup.setRunning(true, now);
        activation.setRunning(true, now);
        CHECK(activation.isExpired(now + 15s));
        CHECK_FALSE(startup.isExpired(now + 60s - 1ns));
        CHECK(startup.isExpired(now + 60s));
    }

    TEST_CASE("the timeout monitor with the longest timeouts still wakes when the control stops")
    {
        // A monitor waiting on an overflowed deadline spins, and one that stop does not wake never wakes; either way,
        // stopping or destroying the control hangs. The control runs on a thread of its own so such a hang fails this
        // check instead of the whole suite.
        // A thread left hanging keeps running until the binary exits; it touches no test state.
        auto destroyed = std::make_shared<std::promise<bool>>();
        auto wasDestroyed = destroyed->get_future();
        std::thread(
            [destroyed]
            {
                // No checks here: this thread may outlive the test case.
                bool started = false;
                {
                    ExecutionControl control(interfaces::Duration::max(), interfaces::Duration::max());
                    started = control.finishCreation().hasValue() && control.attach("physics").hasValue() &&
                              control.play().hasValue();
                    // Gives the monitor time to wait on its overflowed deadline; nothing reports that it does.
                    std::this_thread::sleep_for(20ms);
                    control.stop();
                }
                // Set once the control is destroyed, which joins its monitor.
                destroyed->set_value(started);
            })
            .detach();
        REQUIRE(wasDestroyed.wait_for(5s) == std::future_status::ready);
        CHECK(wasDestroyed.get());
    }

    TEST_CASE("startup requires first start and every explicit declaration")
    {
        ExecutionControl control;
        REQUIRE(control.finishCreation());
        CHECK_FALSE(control.play());
        REQUIRE(control.attach("physics"));
        REQUIRE(control.attach("sensor"));
        CHECK_FALSE(control.attach("sensor"));
        CHECK_FALSE(control.confirmInitialProgress("unknown"));
        REQUIRE(control.confirmInitialProgress("physics"));
        auto waiter = std::async(std::launch::async, [&] { return control.waitForStartup(); });
        StopBeforeJoin cleanup{ control };
        CHECK(waiter.wait_for(20ms) == std::future_status::timeout);
        REQUIRE(control.play());
        CHECK_FALSE(control.attach("late"));
        CHECK_FALSE(control.confirmProgress(1));
        CHECK_FALSE(control.activationReady("physics"));
        CHECK(waiter.wait_for(20ms) == std::future_status::timeout);
        REQUIRE(control.confirmInitialProgress("sensor"));
        REQUIRE(waiter.wait_for(2s) == std::future_status::ready);
        auto ready = waiter.get();
        REQUIRE(ready);
        CHECK(ready.getValue());
        CHECK(control.getCurrentTime() == 0);
        REQUIRE(control.activationReady("physics"));
        CHECK_FALSE(control.activationReady("physics"));
        REQUIRE(control.activationCompleted("physics"));
        CHECK_FALSE(control.activationCompleted("physics"));
    }

    TEST_CASE("a missing startup participant fails continuous execution and wakes waiters")
    {
        ExecutionControl control(30ms);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("present"));
        REQUIRE(control.attach("missing"));
        REQUIRE(control.confirmInitialProgress("present"));
        auto waiter = std::async(std::launch::async, [&] { return control.waitForStartup(); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(control.play());
        REQUIRE(waiter.wait_for(2s) == std::future_status::ready);
        auto result = waiter.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
        CHECK(std::get<std::string>(result.getError().details.at("participant")) == "missing");
        CHECK(std::get<std::string>(result.getError().details.at("phase")) == "startup");
        CHECK(control.getState() == interfaces::SimulationState::eFailed);
        CHECK_FALSE(control.getPublicationGate().acquireInput());
        control.stop();
        CHECK(control.getState() == interfaces::SimulationState::eFailed);
    }

    TEST_CASE("missing ready activation fails bounded caller but idle reactive identity does not")
    {
        ExecutionControl control(2s, 30ms);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        REQUIRE(control.attach("idle_reactive"));
        REQUIRE(control.confirmInitialProgress("physics"));
        REQUIRE(control.confirmInitialProgress("idle_reactive"));
        auto bounded = std::async(std::launch::async, [&] { return control.step(100ns); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(waitRunning(control));
        REQUIRE(control.activationReady("physics"));
        REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
        auto result = bounded.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
        CHECK(std::get<std::string>(result.getError().details.at("participant")) == "physics");
        CHECK(std::get<std::string>(result.getError().details.at("phase")) == "activation");
        CHECK(control.getCurrentTime() == 0);
    }

    TEST_CASE("a new deadline wakes an idle monitor after the previous activation was canceled")
    {
        ExecutionControl control(2s, 30ms);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        REQUIRE(control.confirmInitialProgress("worker"));
        REQUIRE(control.play());
        REQUIRE(control.activationReady("worker"));
        REQUIRE(control.activationCompleted("worker"));
        CHECK(holdsWithoutFailure(control, 80ms));
        REQUIRE(control.activationReady("worker"));
        auto failed = std::async(std::launch::async, [&] { return control.waitForBounded(100); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(failed.wait_for(2s) == std::future_status::ready);
        auto result = failed.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
        CHECK(std::get<std::string>(result.getError().details.at("phase")) == "activation");
    }

    TEST_CASE("bounded pause freezes a pending deadline and resume rearms the monitor")
    {
        ExecutionControl control(2s, 50ms);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        REQUIRE(control.confirmInitialProgress("worker"));
        REQUIRE(control.startRun(1ns));
        REQUIRE(control.activationReady("worker"));
        REQUIRE(control.confirmProgress(1));
        REQUIRE(control.getState() == interfaces::SimulationState::ePaused);
        CHECK(holdsWithoutFailure(control, 120ms));
        REQUIRE(control.startRun(1ns));
        auto failed = std::async(std::launch::async, [&] { return control.waitForBounded(2); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(failed.wait_for(2s) == std::future_status::ready);
        auto result = failed.get();
        REQUIRE_FALSE(result);
        CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
    }

    TEST_CASE("a target at the confirmed time leaves the run pausing, admitting nothing, until the pause settles")
    {
        ExecutionControl control(2s, 2s);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        REQUIRE(control.confirmInitialProgress("worker"));
        REQUIRE(control.startRun(100ns));
        REQUIRE(control.confirmProgress(10));
        CHECK(control.isAdmitting());
        CHECK_FALSE(control.settlePause());
        auto bounded = std::async(std::launch::async, [&] { return control.waitForBounded(100); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(control.setRunTarget(10));
        CHECK(control.getState() == interfaces::SimulationState::eRunning);
        CHECK_FALSE(control.isAdmitting());
        // The pause replaced the target, but has not settled it yet.
        CHECK(bounded.wait_for(50ms) == std::future_status::timeout);
        REQUIRE(control.settlePause());
        CHECK_FALSE(control.settlePause());
        CHECK(control.getState() == interfaces::SimulationState::ePaused);
        CHECK_FALSE(control.isAdmitting());
        REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
        CHECK(bounded.get());
    }

    TEST_CASE("a start while pausing settles the pause and wakes the waiters of the targets it replaced")
    {
        ExecutionControl control(2s, 2s);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        REQUIRE(control.confirmInitialProgress("worker"));
        REQUIRE(control.startRun(100ns));
        REQUIRE(control.confirmProgress(10));
        auto bounded = std::async(std::launch::async, [&] { return control.waitForBounded(100); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(control.setRunTarget(10));
        CHECK(bounded.wait_for(50ms) == std::future_status::timeout);
        const auto started = control.startRun(5ns);
        REQUIRE(started);
        CHECK(started.getValue() == std::optional<interfaces::Timestamp>{ 15 });
        CHECK(control.isAdmitting());
        REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
        CHECK(bounded.get());
    }

    TEST_CASE(
        "a failure while pausing reports the failure to the waiters of the targets the pause replaced, and a stop success")
    {
        ExecutionControl control(2s, 2s);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        REQUIRE(control.confirmInitialProgress("worker"));
        REQUIRE(control.startRun(100ns));
        REQUIRE(control.confirmProgress(50));
        REQUIRE(control.setRunTarget(50));
        auto bounded = std::async(std::launch::async, [&] { return control.waitForBounded(100); });
        StopBeforeJoin cleanup{ control };
        CHECK(bounded.wait_for(50ms) == std::future_status::timeout);
        SUBCASE("a failure")
        {
            control.fail({ interfaces::StatusCode::eDataLoss, "lost while pausing" });
            REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
            const auto result = bounded.get();
            REQUIRE_FALSE(result);
            CHECK(result.getError().code == interfaces::StatusCode::eDataLoss);
        }
        SUBCASE("a stop")
        {
            control.stop();
            REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
            CHECK(bounded.get());
        }
    }

    TEST_CASE("the activation clock runs while pausing and stops once the pause settles")
    {
        ExecutionControl control(2s, 400ms);
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        REQUIRE(control.confirmInitialProgress("worker"));
        REQUIRE(control.play());
        REQUIRE(control.activationReady("worker"));
        REQUIRE(control.confirmProgress(10));
        REQUIRE(control.setRunTarget(10));
        StopBeforeJoin cleanup{ control };
        SUBCASE("an activation that outlasts its timeout while pausing fails the run")
        {
            const auto failure = waitForFailure(control);
            REQUIRE(failure);
            CHECK(failure->code == interfaces::StatusCode::eTimeout);
            CHECK(std::get<std::string>(failure->details.at("phase")) == "activation");
        }
        SUBCASE("once the pause settles the activation's deadline holds")
        {
            REQUIRE(control.settlePause());
            CHECK(holdsWithoutFailure(control, 800ms));
        }
        SUBCASE("a resume keeps the activation's original deadline")
        {
            std::this_thread::sleep_for(300ms);
            SUBCASE("by a start")
            {
                REQUIRE(control.startRun());
            }
            SUBCASE("by a later target")
            {
                REQUIRE(control.setRunTarget(std::nullopt));
            }
            CHECK(control.isAdmitting());
            // About 100 ms of the deadline remain; one renewed by the resume would leave the full 400 ms from here.
            const auto resumed = std::chrono::steady_clock::now();
            const auto failure = waitForFailure(control);
            REQUIRE(failure);
            CHECK(failure->code == interfaces::StatusCode::eTimeout);
            CHECK(std::chrono::steady_clock::now() - resumed < 350ms);
        }
    }

    TEST_CASE("stop and failure release all control wait types before the first run")
    {
        ExecutionControl control;
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("worker"));
        auto startup = std::async(std::launch::async, [&] { return control.waitForStartup(); });
        auto bounded = std::async(std::launch::async, [&] { return control.waitForBounded(1); });
        StopBeforeJoin cleanup{ control };
        bool failed = false;
        SUBCASE("stop")
        {
            control.stop();
        }
        SUBCASE("failure")
        {
            failed = true;
            control.fail({ interfaces::StatusCode::eDataLoss, "terminal wake" });
        }
        REQUIRE(startup.wait_for(1s) == std::future_status::ready);
        REQUIRE(bounded.wait_for(1s) == std::future_status::ready);
        auto started = startup.get();
        if (failed)
        {
            REQUIRE_FALSE(started);
            CHECK(started.getError().code == interfaces::StatusCode::eDataLoss);
        }
        else
        {
            REQUIRE(started);
            CHECK_FALSE(started.getValue());
        }
        auto result = bounded.get();
        CHECK(result.hasValue() != failed);
    }

    TEST_CASE("bounded hold wakes its caller and preserves roster on subsequent runs")
    {
        ExecutionControl control;
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        REQUIRE(control.confirmInitialProgress("physics"));
        auto bounded = std::async(std::launch::async, [&] { return control.step(100ns); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(waitRunning(control));
        CHECK_FALSE(control.play());
        REQUIRE(control.confirmProgress(80));
        CHECK(bounded.wait_for(20ms) == std::future_status::timeout);
        REQUIRE(control.confirmProgress(100));
        REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
        REQUIRE(bounded.get());
        CHECK(control.getState() == interfaces::SimulationState::ePaused);
        CHECK_FALSE(control.attach("late"));
        REQUIRE(control.play());
        REQUIRE(control.waitForStartup());
        REQUIRE(control.activationReady("physics"));
    }

    TEST_CASE("stop immediately wakes startup bounded and publication waits at actual time")
    {
        ExecutionControl control;
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("missing"));
        auto input = control.getPublicationGate().acquireInput();
        REQUIRE(input);
        auto startup = std::async(std::launch::async, [&] { return control.waitForStartup(); });
        auto bounded = std::async(std::launch::async, [&] { return control.step(100ns); });
        auto publication =
            std::async(std::launch::async, [&] { return control.getPublicationGate().acquirePublication(); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(waitRunning(control));
        control.stop();
        control.stop();
        REQUIRE(startup.wait_for(2s) == std::future_status::ready);
        auto result = startup.get();
        REQUIRE(result);
        CHECK_FALSE(result.getValue());
        REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
        CHECK(bounded.get());
        REQUIRE(publication.wait_for(2s) == std::future_status::ready);
        CHECK_FALSE(publication.get());
        CHECK(control.getState() == interfaces::SimulationState::eCompleted);
        CHECK(control.getCurrentTime() == 0);
        CHECK_FALSE(control.play());
        // The held input lease is still alive: stop did not drain it.
    }

    TEST_CASE("execution failure retains diagnostics for every caller")
    {
        ExecutionControl control;
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        auto startup = std::async(std::launch::async, [&] { return control.waitForStartup(); });
        auto bounded = std::async(std::launch::async, [&] { return control.step(100ns); });
        StopBeforeJoin cleanup{ control };
        REQUIRE(waitRunning(control));
        control.fail({ interfaces::StatusCode::eDataLoss,
                       "native publication uncertain",
                       { { "subsystem", std::string("world state") } } });
        REQUIRE(startup.wait_for(2s) == std::future_status::ready);
        REQUIRE(bounded.wait_for(2s) == std::future_status::ready);
        auto first = startup.get();
        auto second = bounded.get();
        REQUIRE_FALSE(first);
        REQUIRE_FALSE(second);
        CHECK(first.getError().code == interfaces::StatusCode::eDataLoss);
        CHECK(second.getError().message == first.getError().message);
        CHECK_FALSE(control.confirmInitialProgress("physics"));
        const auto next = control.step(100ns);
        REQUIRE_FALSE(next);
        CHECK(next.getError().details == first.getError().details);
    }

    TEST_CASE("a bounded step returns its rejected start, and terminal or unknown participants are refused")
    {
        ExecutionControl control;
        REQUIRE(control.finishCreation());
        REQUIRE(control.attach("physics"));
        const auto rejected = control.step(interfaces::Duration(0));
        REQUIRE_FALSE(rejected);
        CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(control.confirmInitialProgress("physics"));
        REQUIRE(control.play());
        StopBeforeJoin cleanup{ control };
        const auto unknown = control.activationCompleted("unknown");
        REQUIRE_FALSE(unknown);
        CHECK(unknown.getError().code == interfaces::StatusCode::eNotFound);
        CHECK(unknown.getError().message == "Unknown participant 'unknown'");

        control.fail({ interfaces::StatusCode::eDataLoss, "lost" });
        for (const auto& refused :
             { control.attachDynamic("late"), control.beginStartup("physics"), control.activationCompleted("physics") })
        {
            REQUIRE_FALSE(refused);
            CHECK(refused.getError().code == interfaces::StatusCode::eDataLoss);
            CHECK(refused.getError().message == "lost");
        }
    }
}
