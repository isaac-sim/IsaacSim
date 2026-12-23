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
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

using namespace isaacsim::common::interfaces;

namespace
{
// An implementation independent of isaacsim::simulation records dispatch through the shared contract.
class RecordingSimulation final : public ISimulation
{
public:
    explicit RecordingSimulation(bool& destroyed) : m_destroyed(destroyed)
    {
    }
    ~RecordingSimulation() override
    {
        m_destroyed = true;
    }

    Result<void> create() override
    {
        calls.push_back("create");
        return _outcome();
    }
    Result<void> play() override
    {
        calls.push_back("play");
        return _outcome();
    }
    Result<void> step(Duration duration) override
    {
        calls.push_back("step");
        lastDuration = duration;
        return _outcome();
    }
    void stop() override
    {
        calls.push_back("stop");
    }
    void fail(Status error) override
    {
        calls.push_back("fail");
        failure = std::move(error);
    }
    Result<void> close() override
    {
        calls.push_back("close");
        return _outcome();
    }
    SimulationState getState() const override
    {
        return SimulationState::ePaused;
    }
    Timestamp getCurrentTime() const override
    {
        return 37;
    }

    std::vector<std::string> calls;
    Duration lastDuration{ 0 };
    std::optional<Status> failure;

private:
    Result<void> _outcome() const
    {
        if (failure)
        {
            return Unexpected(*failure);
        }
        return {};
    }
    bool& m_destroyed;
};

static_assert(std::is_abstract_v<ISimulation>);
// A simulation handles the lifecycle only: data goes through contexts and views.
static_assert(!std::is_base_of_v<IData, ISimulation>);
} // namespace

TEST_SUITE("ISimulation")
{
    TEST_CASE("An independent implementation dispatches the lifecycle through the common interface")
    {
        bool destroyed = false;
        auto implementation = std::make_unique<RecordingSimulation>(destroyed);
        auto& recorded = *implementation;
        std::unique_ptr<ISimulation> simulation = std::move(implementation);
        REQUIRE(simulation->create().hasValue());
        REQUIRE(simulation->play().hasValue());
        REQUIRE(simulation->step(Duration(123)).hasValue());
        CHECK_EQ(recorded.lastDuration.count(), 123);
        const ISimulation& observed = *simulation;
        CHECK_EQ(observed.getState(), SimulationState::ePaused);
        CHECK_EQ(observed.getCurrentTime(), 37);

        simulation->stop();
        REQUIRE(simulation->close().hasValue());
        CHECK(recorded.calls == std::vector<std::string>{ "create", "play", "step", "stop", "close" });
        simulation.reset();
        CHECK(destroyed);
    }

    TEST_CASE("Typed implementation failures propagate through the lifecycle contract")
    {
        bool destroyed = false;
        RecordingSimulation implementation(destroyed);
        ISimulation& simulation = implementation;
        simulation.fail(Status{ StatusCode::eDataLoss, "remote failure" });
        REQUIRE(implementation.failure.has_value());
        CHECK_EQ(implementation.failure->code, StatusCode::eDataLoss);
        CHECK_EQ(implementation.failure->message, "remote failure");
        for (const auto& result :
             { simulation.create(), simulation.play(), simulation.step(Duration(17)), simulation.close() })
        {
            REQUIRE_FALSE(result.hasValue());
            CHECK_EQ(result.getError().code, StatusCode::eDataLoss);
            CHECK_EQ(result.getError().message, "remote failure");
        }
    }
}
