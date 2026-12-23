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

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace test;

TEST_SUITE("Orchestration.LocalExecution")
{
    TEST_CASE("Execution calls report the state that refuses them: creation, timing, an ended run and a closed one")
    {
        auto store = std::make_shared<FakeStore>();
        auto execution = makeExecution(store, 5s, 5s);
        REQUIRE(execution->create());
        CHECK(errorCode(execution->create()) == interfaces::StatusCode::ePreconditionFailed);
        const interfaces::Query recorded(std::string("/r"));

        // Before the first start no time is sealed or mapped, and a run without participants cannot be admitted.
        CHECK_FALSE(store->getMapping());
        CHECK(errorCode(execution->stepToAsync(10, [](interfaces::Result<void>) {})) ==
              interfaces::StatusCode::ePreconditionFailed);
        // An empty batch has nothing to stage; one that selects by filter is refused.
        CHECK(execution->writeInputBatch({}, std::nullopt));
        interfaces::Query filtered;
        filtered.has("time");
        CHECK(errorCode(execution->writeInputBatch({ { filtered, "time", scalar(1.0f) } }, std::nullopt)) ==
              interfaces::StatusCode::eNotSupported);

        REQUIRE(execution->attach("recorder", std::make_shared<Recorder>("/r"), 1));
        auto started = execution->start(interfaces::Duration(10));
        REQUIRE(started);
        REQUIRE(execution->waitForTarget(*started.getValue()));
        // The first start records the run's mapping in the store, for readers of what the run published.
        REQUIRE(store->getMapping());

        // A running target past the end of the timeline cannot be scheduled.
        REQUIRE(execution->start(std::nullopt));
        const auto unscheduled = execution->runUntil(std::numeric_limits<interfaces::Timestamp>::max());
        REQUIRE_FALSE(unscheduled);
        CHECK(unscheduled.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(unscheduled.getError().message == "Run target cannot be scheduled");

        execution->stop();
        const auto removed = execution->removeParticipant("recorder");
        REQUIRE_FALSE(removed);
        CHECK(removed.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(removed.getError().message == "The simulation has ended");
        const auto ended = execution->writeInputBatch({ { recorded, "time", scalar(1.0f) } }, std::nullopt);
        REQUIRE_FALSE(ended);
        CHECK(ended.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(ended.getError().message == "The simulation has ended");

        REQUIRE(execution->close(true));
        const auto closedBatch = execution->writeInputBatch({ { recorded, "time", scalar(1.0f) } }, std::nullopt);
        REQUIRE_FALSE(closedBatch);
        CHECK(closedBatch.getError().message == "The simulation is closed");
    }

    TEST_CASE("A start fails with the store's failure to report its floor or to grant exclusive use")
    {
        const interfaces::Status floorLost{ interfaces::StatusCode::eDataLoss, "floor lost", {} };
        const interfaces::Status held{ interfaces::StatusCode::ePreconditionFailed, "held elsewhere", {} };
        for (const bool floor : { true, false })
        {
            CAPTURE(floor);
            auto store = std::make_shared<FakeStore>();
            if (floor)
            {
                store->setFloorFailure(floorLost);
            }
            else
            {
                store->setExclusiveFailure(held);
            }
            auto execution = makeExecution(store, 5s, 5s);
            REQUIRE(execution->create());
            REQUIRE(execution->attach("recorder", std::make_shared<Recorder>("/r"), 1));
            const auto started = execution->start(interfaces::Duration(10));
            REQUIRE_FALSE(started);
            CHECK(started.getError().message == (floor ? floorLost : held).message);
            CHECK_FALSE(store->isExclusive());
            store->setFloorFailure(std::nullopt);
            REQUIRE(execution->close(true));
        }
    }

    TEST_CASE("An application participant's activation refuses earlier-time misuse, bad prim paths and its own removal")
    {
        auto execution = makeExecution(std::make_shared<FakeStore>(), 5s, 5s);
        REQUIRE(execution->create());
        REQUIRE(execution->attach("app", false, 1, {}));
        auto bound = execution->bind(
            interfaces::SimulationViewContext{ "app", isaacsim::common::interfaces::RationalRate{ 1000000000, 1 } });
        REQUIRE(bound);
        auto handle = bound.getValue();
        const interfaces::Query sensor(std::string("/sensor"));
        REQUIRE(execution->start(interfaces::Duration(5)));
        REQUIRE(handle->open({}).getValue());
        // No activation is open before the first step write.
        const auto idle = handle->readAttributes(sensor, { "value" }, std::nullopt);
        REQUIRE_FALSE(idle);
        CHECK(idle.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(idle.getError().message == "Reads require an active activation");
        for (interfaces::Timestamp time = 0; time < 2; ++time)
        {
            REQUIRE(handle->write({ time, std::nullopt, {} }, {}));
            const auto reply = handle->waitForActivation({});
            REQUIRE(reply);
            REQUIRE(reply.getValue().outcome == interfaces::details::ActivationOutcome::eActivation);
            REQUIRE(reply.getValue().time == time);
        }

        // An earlier-state read must name a time before the open activation; the store then serves it.
        const auto current = handle->readAttributes(sensor, { "value" }, 1);
        REQUIRE_FALSE(current);
        CHECK(current.getError().code == interfaces::StatusCode::eOutOfRange);
        CHECK(current.getError().message == "Read time must precede the current activation");
        const auto earlier = handle->readAttributes(sensor, { "value" }, 0);
        REQUIRE_FALSE(earlier);
        CHECK(earlier.getError().message == "Multi-attribute reads are unavailable");

        const auto relative = handle->stageStructure({ "relative" }, "/sensor");
        REQUIRE_FALSE(relative);
        CHECK(relative.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(relative.getError().message.find("'relative'") != std::string::npos);
        const auto source = handle->stageStructure({ "/copy" }, "sensor");
        REQUIRE_FALSE(source);
        CHECK(source.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(source.getError().message.find("'sensor'") != std::string::npos);

        // The participant's own thread holds its activation open, so it cannot remove itself.
        const auto removed = execution->removeParticipant("app");
        REQUIRE_FALSE(removed);
        CHECK(removed.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(removed.getError().message == "A participant cannot remove its own activation");
        execution->stop();
        REQUIRE(execution->close(true));
    }
}
