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

#pragma once

#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <functional>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{
namespace test
{

/**
 * @brief A World State handler whose calls run the functions a test sets; a call without one succeeds empty.
 */
class ScriptedHandler final : public IWorldStateHandler
{
public:
    std::function<CallStatus(IServerCall&,
                             const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest&,
                             nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse&)>
        read;
    std::function<CallStatus(IServerCall&,
                             const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest&,
                             nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse&)>
        write;
    std::function<CallStatus(IServerCall&,
                             const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest&,
                             nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse&)>
        time;

    CallStatus readWorldState(IServerCall& call,
                              const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
                              nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response) override
    {
        return read ? read(call, request, response) : CallStatus{};
    }

    CallStatus writeWorldState(IServerCall& call,
                               const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request,
                               nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse& response) override
    {
        return write ? write(call, request, response) : CallStatus{};
    }

    CallStatus readSimulationTime(IServerCall& call,
                                  const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest& request,
                                  nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse& response) override
    {
        return time ? time(call, request, response) : CallStatus{};
    }
};

} // namespace test
} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
