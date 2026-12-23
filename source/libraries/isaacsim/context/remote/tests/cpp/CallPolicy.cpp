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

#include "../../src/CallPolicy.hpp"

#include <doctest/doctest.h>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>

#include <FakeClientCall.hpp>
#include <string>

namespace
{

namespace protocol = isaacsim::protocol::ovsim;
namespace remote = isaacsim::context::remote;

using isaacsim::testing::FakeClientCall;
using protocol::CallCode;

protocol::CallStatus failed(CallCode code, bool messageTooLarge = false)
{
    return protocol::CallStatus{ code, "failed", {}, messageTooLarge };
}

/** @brief A call the service answered with its status code trailer. */
FakeClientCall reported()
{
    FakeClientCall call;
    call.addTrailer(std::string(protocol::g_kStatusCodeMetadata), "3");
    return call;
}

} // namespace

TEST_SUITE("isaacsim.context.remote.CallPolicy")
{
    TEST_CASE("A call is sent again only while the service did not answer it")
    {
        const FakeClientCall silent;
        for (const auto code : { CallCode::eUnavailable, CallCode::eDeadlineExceeded, CallCode::eResourceExhausted })
        {
            CAPTURE(static_cast<int>(code));
            CHECK(remote::details::isTransient(silent, failed(code)));
            // An answer of the service is final, as is an idle long poll.
            CHECK_FALSE(remote::details::isTransient(reported(), failed(code)));
            FakeClientCall idle;
            idle.addTrailer(std::string(protocol::g_kLongPollIdleMetadata), "1");
            CHECK_FALSE(remote::details::isTransient(idle, failed(code)));
        }
        // A message over the size limit fails the same way when it is sent again.
        CHECK_FALSE(remote::details::isTransient(silent, failed(CallCode::eResourceExhausted, true)));
        for (const auto code : { CallCode::eOk, CallCode::eCancelled, CallCode::eUnknown, CallCode::eInvalidArgument,
                                 CallCode::eFailedPrecondition, CallCode::eInternal, CallCode::eUnauthenticated })
        {
            CAPTURE(static_cast<int>(code));
            CHECK_FALSE(remote::details::isTransient(silent, failed(code)));
        }
    }

    TEST_CASE("A step write's outcome is unknown when the service did not answer it")
    {
        const FakeClientCall silent;
        for (const auto code : { CallCode::eUnavailable, CallCode::eDeadlineExceeded, CallCode::eResourceExhausted,
                                 CallCode::eUnknown, CallCode::eInternal, CallCode::eCancelled })
        {
            CAPTURE(static_cast<int>(code));
            CHECK(remote::details::isOutcomeUnknown(silent, failed(code)));
            CHECK_FALSE(remote::details::isOutcomeUnknown(reported(), failed(code)));
        }
        CHECK_FALSE(remote::details::isOutcomeUnknown(silent, failed(CallCode::eResourceExhausted, true)));
        for (const auto code : { CallCode::eInvalidArgument, CallCode::eFailedPrecondition, CallCode::eAborted })
        {
            CAPTURE(static_cast<int>(code));
            CHECK_FALSE(remote::details::isOutcomeUnknown(silent, failed(code)));
        }
    }
}
