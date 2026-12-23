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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/details/RunState.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>

namespace interfaces = isaacsim::common::interfaces;

using isaacsim::simulation::details::RunState;
using namespace std::chrono_literals;

TEST_SUITE("Orchestration.RunState")
{
    TEST_CASE("creation stays paused and rejected startup does not freeze setup")
    {
        RunState state;
        CHECK(state.getState() == interfaces::SimulationState::eCreated);
        CHECK_FALSE(state.start(1).hasValue());
        REQUIRE(state.finishCreation().hasValue());
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        CHECK(state.getCurrentTime() == 0);
        CHECK_FALSE(state.finishCreation().hasValue());
        const auto noParticipants = state.start(0);
        REQUIRE_FALSE(noParticipants.hasValue());
        CHECK(noParticipants.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK_FALSE(state.isConfigurationFrozen());
        CHECK_FALSE(state.start(1, 0ns).hasValue());
        CHECK_FALSE(state.start(1, -1ns).hasValue());
        CHECK_FALSE(state.isConfigurationFrozen());
        // checkStart reports what start would do without changing anything.
        CHECK(state.checkStart(0, std::nullopt).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(state.checkStart(1, 0ns).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK_FALSE(state.checkStart(1, std::nullopt).getValue().has_value());
        CHECK(state.checkStart(1, 5ns).getValue() == std::optional<interfaces::Timestamp>{ 5 });
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        REQUIRE(state.start(1).hasValue());
        CHECK(state.isConfigurationFrozen());
        CHECK(state.getState() == interfaces::SimulationState::eRunning);
        CHECK_FALSE(state.getTarget().has_value());
        CHECK(state.getCurrentTime() == 0); // Admission alone confirms no execution.
    }

    TEST_CASE("bounded run holds at target and rejects replacing an active request")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(2, 10ns).hasValue());
        REQUIRE(state.getTarget().has_value());
        const auto firstTarget = *state.getTarget();
        CHECK(firstTarget == 10);
        const auto repeat = state.start(2, 10ns);
        REQUIRE_FALSE(repeat.hasValue());
        CHECK(repeat.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK_FALSE(state.start(2).hasValue());
        CHECK(state.getTarget() == firstTarget);
        CHECK_FALSE(state.getBoundedOutcome(firstTarget).has_value());
        REQUIRE(state.confirmProgress(9).hasValue());
        CHECK_FALSE(state.getBoundedOutcome(firstTarget).has_value());
        REQUIRE(state.confirmProgress(10).hasValue());
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        CHECK(state.isConfigurationFrozen());
        REQUIRE(state.start(2, 5ns).hasValue());
        CHECK(state.getTarget() == 15);
        // The first waiter can wake after another controller starts the next run.
        REQUIRE(state.getBoundedOutcome(firstTarget).has_value());
        CHECK(state.getBoundedOutcome(firstTarget)->hasValue());
        CHECK_FALSE(state.getBoundedOutcome(15).has_value());
    }

    TEST_CASE("stop interrupts bounded execution successfully at actual progress")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1, 100ns).hasValue());
        REQUIRE(state.confirmProgress(7).hasValue());
        CHECK(state.stop());
        CHECK_FALSE(state.stop());
        CHECK(state.getState() == interfaces::SimulationState::eCompleted);
        CHECK(state.getCurrentTime() == 7);
        REQUIRE(state.getBoundedOutcome(100).has_value());
        CHECK(state.getBoundedOutcome(100)->hasValue());
        CHECK_FALSE(state.start(1).hasValue());
        REQUIRE(state.confirmProgress(100).hasValue()); // Late native completion cannot invent terminal progress.
        CHECK(state.getCurrentTime() == 7);
        CHECK_FALSE(state.fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "late native failure" }));
        CHECK(state.getState() == interfaces::SimulationState::eCompleted);
    }

    TEST_CASE("failure reaches waiters and survives repeated stop without losing diagnostics")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1, 100ns).hasValue());
        REQUIRE(state.confirmProgress(3).hasValue());
        CHECK(state.fail(interfaces::Status{ interfaces::StatusCode::eDataLoss,
                                             "native publication failed",
                                             { { "subsystem", std::string("world-state") } } }));
        CHECK_FALSE(state.stop());
        CHECK_FALSE(state.fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "secondary failure" }));
        CHECK(state.getState() == interfaces::SimulationState::eFailed);
        CHECK(state.getCurrentTime() == 3);
        auto outcome = state.getBoundedOutcome(100);
        REQUIRE(outcome.has_value());
        REQUIRE_FALSE(outcome->hasValue());
        CHECK(outcome->getError().code == interfaces::StatusCode::eDataLoss);
        CHECK(outcome->getError().message == "native publication failed");
        CHECK(std::get<std::string>(outcome->getError().details.at("subsystem")) == "world-state");
        CHECK_FALSE(state.start(1).hasValue());
    }

    TEST_CASE("progress regression target overshoot and duration overflow do not advance time")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        CHECK_FALSE(state.confirmProgress(1).hasValue());
        REQUIRE(state.start(1, 10ns).hasValue());
        REQUIRE(state.confirmProgress(5).hasValue());
        CHECK_FALSE(state.confirmProgress(4).hasValue());
        CHECK_FALSE(state.confirmProgress(11).hasValue());
        CHECK(state.getCurrentTime() == 5);
        REQUIRE(state.confirmProgress(10).hasValue());
        const auto invalid = state.start(1, interfaces::Duration(std::numeric_limits<int64_t>::max()));
        REQUIRE_FALSE(invalid.hasValue());
        CHECK(invalid.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        REQUIRE(state.start(1).hasValue());
        REQUIRE(state.confirmProgress(std::numeric_limits<int64_t>::max()).hasValue());
        CHECK(state.getCurrentTime() == std::numeric_limits<int64_t>::max());
    }

    TEST_CASE("the target of a running run can be extended, removed or pulled in, and a pause completes waiters")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        // Only a running run has a target to move.
        CHECK(state.setTarget(5).getError().code == interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(state.start(1, 20ns).hasValue());
        REQUIRE(state.confirmProgress(10).hasValue());

        // Extended, a waiter for the old target completes once time passes it.
        REQUIRE(state.setTarget(30).hasValue());
        CHECK(state.getTarget() == std::optional<interfaces::Timestamp>{ 30 });
        CHECK_FALSE(state.getBoundedOutcome(20).has_value());
        REQUIRE(state.confirmProgress(20).hasValue());
        CHECK(state.getBoundedOutcome(20).has_value());
        CHECK(state.getState() == interfaces::SimulationState::eRunning);

        // Removed, the run continues until stopped.
        REQUIRE(state.setTarget(std::nullopt).hasValue());
        CHECK_FALSE(state.getTarget().has_value());
        REQUIRE(state.confirmProgress(25).hasValue());
        CHECK(state.getState() == interfaces::SimulationState::eRunning);

        // A target before the confirmed time is refused, and one at it leaves the run pausing, still running, until
        // its owner settles the pause.
        CHECK(state.setTarget(24).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(state.getState() == interfaces::SimulationState::eRunning);
        CHECK_FALSE(state.isPausing());
        REQUIRE(state.setTarget(25).hasValue());
        CHECK(state.isPausing());
        CHECK(state.getState() == interfaces::SimulationState::eRunning);
        CHECK_FALSE(state.getBoundedOutcome(30).has_value());
        REQUIRE(state.settlePause());
        CHECK_FALSE(state.settlePause());
        CHECK_FALSE(state.isPausing());
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        CHECK_FALSE(state.getTarget().has_value());
        // The run paused before the target it replaced, which completes its waiter at the progress reached.
        const auto paused = state.getBoundedOutcome(30);
        REQUIRE(paused.has_value());
        CHECK(paused->hasValue());
        CHECK(state.getCurrentTime() == 25);
        // A target no run had is not completed by the pause.
        CHECK_FALSE(state.getBoundedOutcome(40).has_value());

        // Pulled in to a later time, the run pauses once it gets there.
        REQUIRE(state.start(1, 20ns).hasValue());
        REQUIRE(state.setTarget(30).hasValue());
        CHECK_FALSE(state.getBoundedOutcome(45).has_value());
        REQUIRE(state.confirmProgress(30).hasValue());
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        CHECK(state.getBoundedOutcome(45).has_value());

        // A later run keeps the waiter complete before its waiting thread wakes, unless it is the run's own target.
        REQUIRE(state.start(1, 5ns).hasValue());
        CHECK(state.getBoundedOutcome(45).has_value());
        CHECK(state.getBoundedOutcome(30).has_value());
        CHECK_FALSE(state.getBoundedOutcome(35).has_value());
        REQUIRE(state.confirmProgress(35).hasValue());
        REQUIRE(state.start(1, 10ns).hasValue());
        CHECK_FALSE(state.getBoundedOutcome(45).has_value());
        REQUIRE(state.confirmProgress(45).hasValue());
        CHECK(state.getBoundedOutcome(45).has_value());
    }

    TEST_CASE("a start or a later target while pausing settles the pause first and resumes the run")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1, 20ns).hasValue());
        REQUIRE(state.confirmProgress(10).hasValue());
        // Confirmed progress that reaches a target pauses at once; a target set at the confirmed time pauses later.
        REQUIRE(state.setTarget(10).hasValue());
        REQUIRE(state.isPausing());
        CHECK(state.checkStart(1, 5ns).hasValue());
        REQUIRE(state.start(1, 5ns).hasValue());
        CHECK_FALSE(state.isPausing());
        CHECK(state.getTarget() == std::optional<interfaces::Timestamp>{ 15 });
        // The start settled the pause before the target it replaced, which completes that target's waiter.
        const auto replaced = state.getBoundedOutcome(20);
        REQUIRE(replaced.has_value());
        CHECK(replaced->hasValue());
        CHECK_FALSE(state.getBoundedOutcome(15).has_value());

        // A later target resumes a pausing run as a start does: the pause settles the target it replaced.
        REQUIRE(state.setTarget(10).hasValue());
        REQUIRE(state.isPausing());
        CHECK_FALSE(state.getBoundedOutcome(15).has_value());
        REQUIRE(state.setTarget(12).hasValue());
        CHECK_FALSE(state.isPausing());
        const auto resumed = state.getBoundedOutcome(15);
        REQUIRE(resumed.has_value());
        CHECK(resumed->hasValue());
        REQUIRE(state.confirmProgress(12).hasValue());
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        CHECK_FALSE(state.settlePause());
    }

    TEST_CASE("the pause target set again while pausing changes nothing")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1, 20ns).hasValue());
        REQUIRE(state.confirmProgress(10).hasValue());
        REQUIRE(state.setTarget(10).hasValue());
        REQUIRE(state.isPausing());
        REQUIRE(state.setTarget(10).hasValue());
        CHECK(state.isPausing());
        CHECK(state.getTarget() == std::optional<interfaces::Timestamp>{ 10 });
        // The replaced target stays outstanding until the pause settles.
        CHECK_FALSE(state.getBoundedOutcome(20).has_value());
        CHECK(state.getLatestPendingTarget() == std::optional<interfaces::Timestamp>{ 20 });
        REQUIRE(state.settlePause());
        CHECK(state.getBoundedOutcome(20).has_value());
        CHECK_FALSE(state.getLatestPendingTarget().has_value());
    }

    TEST_CASE("a target that a pause replaced, set again while pausing, waits for this run")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1, 20ns).hasValue());
        REQUIRE(state.confirmProgress(10).hasValue());
        REQUIRE(state.setTarget(10).hasValue());
        REQUIRE(state.isPausing());
        REQUIRE(state.setTarget(20).hasValue());
        CHECK_FALSE(state.isPausing());
        CHECK_FALSE(state.getBoundedOutcome(20).has_value());
        REQUIRE(state.confirmProgress(20).hasValue());
        const auto reached = state.getBoundedOutcome(20);
        REQUIRE(reached.has_value());
        CHECK(reached->hasValue());
    }

    TEST_CASE("a wait the run paused before stays complete when a later run fails")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1, 40ns).hasValue());
        REQUIRE(state.confirmProgress(10).hasValue());
        REQUIRE(state.setTarget(20).hasValue());
        REQUIRE(state.confirmProgress(20).hasValue());
        REQUIRE(state.getState() == interfaces::SimulationState::ePaused);
        REQUIRE(state.start(1, 5ns).hasValue());
        REQUIRE(state.fail(interfaces::Status{ interfaces::StatusCode::eDataLoss, "lost", {} }));
        const auto settled = state.getBoundedOutcome(40);
        REQUIRE(settled.has_value());
        CHECK(settled->hasValue());
        const auto pending = state.getBoundedOutcome(25);
        REQUIRE(pending.has_value());
        CHECK_FALSE(pending->hasValue());
    }

    TEST_CASE("a pause before any run completes no bounded wait, and a failure is reported to it")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        CHECK(state.getState() == interfaces::SimulationState::ePaused);
        CHECK_FALSE(state.getBoundedOutcome(1).has_value());
        REQUIRE(state.fail(interfaces::Status{ interfaces::StatusCode::eDataLoss, "lost", {} }));
        const auto failed = state.getBoundedOutcome(1);
        REQUIRE(failed.has_value());
        REQUIRE_FALSE(failed->hasValue());
        CHECK(failed->getError().code == interfaces::StatusCode::eDataLoss);
    }

    TEST_CASE("a participant failure between checking and starting a step reaches the caller")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.checkStart(1, 10ns).hasValue());
        const interfaces::Status failure{ interfaces::StatusCode::eInvalidArgument,
                                          "Unknown participant 'integrator'",
                                          { { "participant", std::string("integrator") } } };
        REQUIRE(state.fail(failure));

        const auto checked = state.checkStart(1, 10ns);
        REQUIRE_FALSE(checked.hasValue());
        CHECK(checked.getError().code == failure.code);
        CHECK(checked.getError().message == failure.message);
        const auto started = state.start(1, 10ns);
        REQUIRE_FALSE(started.hasValue());
        CHECK(started.getError().code == failure.code);
        CHECK(started.getError().message == failure.message);
        CHECK(started.getError().details == failure.details);
    }

    TEST_CASE("a failed run reports its failure when its target is moved")
    {
        RunState state;
        REQUIRE(state.finishCreation().hasValue());
        REQUIRE(state.start(1).hasValue());
        REQUIRE(state.fail(interfaces::Status{ interfaces::StatusCode::eDataLoss, "lost", {} }));
        const auto moved = state.setTarget(10);
        REQUIRE_FALSE(moved.hasValue());
        CHECK(moved.getError().code == interfaces::StatusCode::eDataLoss);
        CHECK(moved.getError().message == "lost");
        // A stopped run has no failure; moving its target is refused.
        RunState stopped;
        REQUIRE(stopped.finishCreation().hasValue());
        REQUIRE(stopped.start(1).hasValue());
        REQUIRE(stopped.stop());
        CHECK(stopped.setTarget(10).getError().code == interfaces::StatusCode::ePreconditionFailed);
    }
}

TEST_CASE("Outstanding bounded target inspection includes replaced targets until a pause settles them")
{
    RunState state;
    REQUIRE(state.finishCreation());
    CHECK_FALSE(state.getLatestPendingTarget());
    REQUIRE(state.start(1, 100ns));
    CHECK(state.getLatestPendingTarget() == 100);
    REQUIRE(state.setTarget(std::nullopt));
    CHECK(state.getLatestPendingTarget() == 100);
    REQUIRE(state.setTarget(50));
    CHECK(state.getLatestPendingTarget() == 100);
    REQUIRE(state.confirmProgress(40));
    CHECK(state.getLatestPendingTarget() == 100);
    REQUIRE(state.confirmProgress(50));
    CHECK_FALSE(state.getLatestPendingTarget());
    REQUIRE(state.getBoundedOutcome(100));
    REQUIRE(state.start(1, 20ns));
    CHECK(state.getLatestPendingTarget() == 70);
    REQUIRE(state.confirmProgress(70));
    CHECK_FALSE(state.getLatestPendingTarget());
}
