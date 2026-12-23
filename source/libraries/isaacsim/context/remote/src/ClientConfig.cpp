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

#include "ClientConfig.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>

#include <chrono>
#include <memory>
#include <optional>
#include <string_view>

namespace isaacsim
{
namespace context
{
namespace remote
{
namespace details
{

namespace interfaces = common::interfaces;

std::optional<interfaces::Status> checkClientConfig(const std::shared_ptr<protocol::ovsim::IWorldStateConnection>& connection,
                                                    std::string_view simulationId,
                                                    std::string_view accessToken,
                                                    std::chrono::milliseconds deadline)
{
    if (!connection || simulationId.empty() || deadline.count() <= 0)
    {
        return interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                   "The connection must not be null, the simulation identifier must not be empty, and "
                                   "the deadline must be positive",
                                   {} };
    }
    if (auto invalid = isaacsim::protocol::ovsim::checkAccessToken(accessToken))
    {
        return invalid;
    }
    return isaacsim::protocol::ovsim::checkCapabilities(connection->getCapabilities());
}

} // namespace details
} // namespace remote
} // namespace context
} // namespace isaacsim
