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

#include "../../src/ClientConfig.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/remote/RemoteSimulationControl.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>

#include <FakeConnection.hpp>
#include <memory>
#include <optional>
#include <string>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace remote = isaacsim::context::remote;

using interfaces::StatusCode;
using isaacsim::testing::FakeConnection;

/** @brief Check the shared client settings that @p config holds. */
std::optional<interfaces::Status> check(const remote::RemoteSimulationClientConfig& config)
{
    return remote::details::checkClientConfig(
        config.connection, config.simulationId, config.accessToken, config.deadline);
}

} // namespace

TEST_SUITE("isaacsim.context.remote.ClientConfig")
{
    TEST_CASE("Client settings need a connection, a simulation, a positive deadline and a 32-byte token, if any")
    {
        using namespace std::chrono_literals;
        const auto connection = std::make_shared<FakeConnection>();
        CHECK_FALSE(check({ connection, "sim", "", 1s }));
        CHECK_FALSE(check({ connection, "sim", std::string(32, 'k'), 1s }));
        for (const remote::RemoteSimulationClientConfig& invalid :
             { remote::RemoteSimulationClientConfig{ nullptr, "sim", "", 1s },
               remote::RemoteSimulationClientConfig{ connection, "", "", 1s },
               remote::RemoteSimulationClientConfig{ connection, "sim", "", 0s },
               remote::RemoteSimulationClientConfig{ connection, "sim", "short", 1s } })
        {
            const auto refused = check(invalid);
            REQUIRE(refused);
            CHECK_EQ(refused->code, StatusCode::eInvalidArgument);
        }
        // Nothing was sent to check them.
        CHECK_EQ(connection->prepared.load(), 0);
    }

    TEST_CASE("Client settings need a connection that carries every capability the protocol needs")
    {
        using namespace std::chrono_literals;
        const auto connection = std::make_shared<FakeConnection>();
        connection->capabilities.errorDetails = false;
        const auto refused = check({ connection, "sim", "", 1s });
        REQUIRE(refused);
        CHECK_EQ(refused->code, StatusCode::eNotSupported);
        CHECK_NE(refused->message.find("error details"), std::string::npos);
        // The data and control clients refuse it as they are made.
        CHECK_EQ(remote::RemoteSimulationData::connect({ connection, "sim", "", 1s }).getError().code,
                 StatusCode::eNotSupported);
        CHECK_EQ(remote::RemoteSimulationControl::connect({ connection, "sim", "", 1s }).getError().code,
                 StatusCode::eNotSupported);
        CHECK_EQ(remote::RemoteSimulationData::connect({ nullptr, "sim", "", 1s }).getError().code,
                 StatusCode::eInvalidArgument);
        CHECK_EQ(remote::RemoteSimulationControl::connect({ nullptr, "sim", "", 1s }).getError().code,
                 StatusCode::eInvalidArgument);
    }
}
