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

#include <isaacsim/context/remote/Export.h>
#include <isaacsim/protocol/ovsim/Call.hpp>

namespace isaacsim
{
namespace context
{
namespace remote
{
namespace details
{

/**
 * @brief Whether a failed call may be sent again unchanged: the service was not reached, was busy, or did not answer.
 * @details A failure the service reports, with its status code trailer, is an answer, as is an idle long poll and a
 * message too large to send or receive.
 * @param[in] call The finished call, which holds the trailers.
 * @param[in] status The call's status.
 * @return True for CallCode::eUnavailable, CallCode::eDeadlineExceeded, or CallCode::eResourceExhausted without
 * CallStatus::messageTooLarge, when the service sent neither trailer.
 */
ISAACSIM_CONTEXT_REMOTE_API bool isTransient(const isaacsim::protocol::ovsim::IClientCall& call,
                                             const isaacsim::protocol::ovsim::CallStatus& status);

/**
 * @brief Whether a step write that failed this way may still have been applied: the service did not answer it.
 * @details As isTransient(), plus the failures a call that broke off on the way can end with.
 * @param[in] call The finished call, which holds the trailers.
 * @param[in] status The call's status.
 * @return True for a transient failure, or for CallCode::eUnknown, CallCode::eInternal or CallCode::eCancelled
 * without the status code trailer.
 */
ISAACSIM_CONTEXT_REMOTE_API bool isOutcomeUnknown(const isaacsim::protocol::ovsim::IClientCall& call,
                                                  const isaacsim::protocol::ovsim::CallStatus& status);

} // namespace details
} // namespace remote
} // namespace context
} // namespace isaacsim
