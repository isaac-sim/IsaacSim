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

#include "CallPolicy.hpp"

#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>

namespace isaacsim
{
namespace context
{
namespace remote
{
namespace details
{

namespace protocol = isaacsim::protocol::ovsim;

bool isTransient(const protocol::IClientCall& call, const protocol::CallStatus& status)
{
    if (protocol::reportedStatusCode(call) || call.getTrailer(protocol::g_kLongPollIdleMetadata))
    {
        return false;
    }
    switch (status.code)
    {
    case protocol::CallCode::eUnavailable:
    case protocol::CallCode::eDeadlineExceeded:
        return true;
    case protocol::CallCode::eResourceExhausted:
        return !status.messageTooLarge;
    default:
        return false;
    }
}

bool isOutcomeUnknown(const protocol::IClientCall& call, const protocol::CallStatus& status)
{
    if (isTransient(call, status))
    {
        return true;
    }
    if (protocol::reportedStatusCode(call))
    {
        return false;
    }
    switch (status.code)
    {
    case protocol::CallCode::eUnknown:
    case protocol::CallCode::eInternal:
    case protocol::CallCode::eCancelled:
        return true;
    default:
        return false;
    }
}

} // namespace details
} // namespace remote
} // namespace context
} // namespace isaacsim
