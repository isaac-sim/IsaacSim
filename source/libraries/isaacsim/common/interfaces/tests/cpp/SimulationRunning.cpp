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
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>

#include <string>

using namespace isaacsim::common::interfaces;

TEST_SUITE("isaacsim.common.interfaces.SimulationRunning")
{
    TEST_CASE("A refusal while a simulation runs is PRECONDITION_FAILED with its detail and names the remedies")
    {
        const auto refused = details::makeSimulationRunning("rigid-body:velocities");
        CHECK(refused.code == StatusCode::ePreconditionFailed);
        REQUIRE(refused.details.count(std::string(details::g_kSimulationRunningDetail)) == 1);
        CHECK(refused.details.at(std::string(details::g_kSimulationRunningDetail)) == DetailValue(true));
        CHECK(refused.message.find("'rigid-body:velocities'") != std::string::npos);
        CHECK(refused.message.find("participant") != std::string::npos);
        CHECK(refused.message.find("wait_until_paused()") != std::string::npos);
    }

    TEST_CASE("Only a failure with the detail set is a refusal while a simulation runs")
    {
        CHECK(details::isSimulationRunning(details::makeSimulationRunning("rigid-body:velocities")));
        CHECK_FALSE(details::isSimulationRunning(Status{ StatusCode::ePreconditionFailed, "closed", {} }));
        auto cleared = details::makeSimulationRunning("rigid-body:velocities");
        cleared.details[std::string(details::g_kSimulationRunningDetail)] = false;
        CHECK_FALSE(details::isSimulationRunning(cleared));
    }
}
