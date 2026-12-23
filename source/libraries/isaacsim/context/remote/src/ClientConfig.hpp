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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/remote/Export.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string_view>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{
class IWorldStateConnection;
} // namespace ovsim
} // namespace protocol

namespace context
{
namespace remote
{
namespace details
{

/**
 * @brief Check the settings every World State client shares.
 * @param[in] connection Connection the client calls the service on.
 * @param[in] simulationId Identifier of the simulation the client addresses.
 * @param[in] accessToken Token the client sends with each call, or empty for none.
 * @param[in] deadline Deadline of each call.
 * @return No value when valid; StatusCode::eInvalidArgument for a null connection, an empty simulation identifier, a
 * deadline that is not positive, or an access token that is not 32 bytes; or StatusCode::eNotSupported for a
 * connection that lacks a capability the protocol needs.
 */
ISAACSIM_CONTEXT_REMOTE_API std::optional<common::interfaces::Status> checkClientConfig(
    const std::shared_ptr<protocol::ovsim::IWorldStateConnection>& connection,
    std::string_view simulationId,
    std::string_view accessToken,
    std::chrono::milliseconds deadline);

} // namespace details
} // namespace remote
} // namespace context
} // namespace isaacsim
