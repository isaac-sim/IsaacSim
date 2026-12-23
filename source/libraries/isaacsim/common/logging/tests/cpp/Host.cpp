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

#include "isaacsim/common/logging/Logging.hpp"
#include "isaacsim/common/logging/LoggingHost.h"

#include <carb/Defines.h>
#include <carb/logging/ILogging.h>

#include <doctest/doctest.h>
#include <fmt/core.h>
#include <fmt/format.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace
{

struct ThrowingFormatProbe
{
};

struct HostState
{
    std::mutex mutex;
    std::condition_variable condition;
    bool blockSubmission{ false };
    bool submissionEntered{ false };
    bool releaseSubmission{ false };
    std::atomic<size_t> registrations{ 0 };
    std::atomic<size_t> removals{ 0 };
    std::atomic<size_t> submissions{ 0 };
    std::atomic<size_t> flushes{ 0 };
    IsaacSimCommonLoggingHostToken token{ 0 };
    std::atomic<int> reentrantDetach{ -1 };
};

HostState* g_hostState{ nullptr };

void CARB_ABI addChannel(const char*, int32_t* level, const char*)
{
    *level = std::numeric_limits<int32_t>::min();
    ++g_hostState->registrations;
}

void CARB_ABI removeChannel(const char*, int32_t*)
{
    ++g_hostState->removals;
}

void CARB_ABI submit(const char*, int32_t, const char*, const char*, int, const char*, ...)
{
    HostState& state = *g_hostState;
    ++state.submissions;
    state.reentrantDetach = isaacsimCommonLoggingDetachCarboniteHost(state.token);
    std::unique_lock<std::mutex> lock(state.mutex);
    state.submissionEntered = true;
    state.condition.notify_all();
    if (state.blockSubmission)
    {
        state.condition.wait(lock, [&state] { return state.releaseSubmission; });
    }
}

void CARB_ABI flushHost()
{
    ++g_hostState->flushes;
}

} // namespace

namespace fmt
{

template <>
struct formatter<ThrowingFormatProbe> : formatter<int>
{
    template <typename FormatContext>
    auto format(const ThrowingFormatProbe&, FormatContext& context) -> decltype(context.out())
    {
        throw std::runtime_error("formatter failure");
    }
};

} // namespace fmt

TEST_CASE("Borrowed host lifecycle drains submissions and disables logging")
{
    using namespace isaacsim::common::logging;
    HostState state;
    g_hostState = &state;
    carb::logging::ILogging host{};
    host.addChannel = addChannel;
    host.removeChannel = removeChannel;
    host.log = submit;
    host.flushLogs = flushHost;

    Logger beforeAttachment("isaacsim.test.host.before");
    REQUIRE(isaacsimCommonLoggingAttachCarboniteHost(&host, &state.token) == ISAACSIM_COMMON_LOGGING_HOST_SUCCESS);
    CHECK(state.token != 0);
    CHECK(state.registrations == 1);
    CHECK(beforeAttachment.isEnabled(LogLevel::eInfo));
    Logger afterAttachment("isaacsim.test.host.after");
    CHECK(state.registrations == 2);
    IsaacSimCommonLoggingHostToken otherToken = 123;
    CHECK(isaacsimCommonLoggingAttachCarboniteHost(&host, &otherToken) ==
          ISAACSIM_COMMON_LOGGING_HOST_ALREADY_INITIALIZED);
    CHECK(otherToken == 123);
    CHECK(isaacsimCommonLoggingDetachCarboniteHost(state.token + 1) == ISAACSIM_COMMON_LOGGING_HOST_NOT_OWNER);

    CHECK_NOTHROW(beforeAttachment.logFormatted(LogLevel::eInfo, {}, "{}", ThrowingFormatProbe{}));
    CHECK_NOTHROW(beforeAttachment.reportFormatted({}, "{}", ThrowingFormatProbe{}));
    CHECK(state.submissions == 0);
    beforeAttachment.log(LogLevel::eInfo, "host record");
    CHECK(state.submissions == 1);
    CHECK(state.reentrantDetach == ISAACSIM_COMMON_LOGGING_HOST_INVALID_ARGUMENT);
    flush();
    CHECK(state.flushes == 1);

    {
        const std::lock_guard<std::mutex> lock(state.mutex);
        state.blockSubmission = true;
        state.submissionEntered = false;
    }
    std::thread submission([&beforeAttachment] { beforeAttachment.log(LogLevel::eInfo, "pending host record"); });
    bool entered;
    {
        std::unique_lock<std::mutex> lock(state.mutex);
        entered = state.condition.wait_for(lock, std::chrono::seconds(5), [&state] { return state.submissionEntered; });
    }
    CHECK(entered);
    auto detach =
        std::async(std::launch::async, [&state] { return isaacsimCommonLoggingDetachCarboniteHost(state.token); });
    CHECK(detach.wait_for(std::chrono::milliseconds(25)) == std::future_status::timeout);
    CHECK(state.removals == 0);
    {
        const std::lock_guard<std::mutex> lock(state.mutex);
        state.releaseSubmission = true;
    }
    state.condition.notify_all();
    submission.join();
    CHECK(detach.get() == ISAACSIM_COMMON_LOGGING_HOST_SUCCESS);
    CHECK(state.removals == 2);
    CHECK(state.flushes == 2);
    CHECK_FALSE(beforeAttachment.isEnabled(LogLevel::eError));
    afterAttachment.log(LogLevel::eError, "must not reach detached host");
    CHECK(state.submissions == 2);
    CHECK(isaacsimCommonLoggingDetachCarboniteHost(state.token) == ISAACSIM_COMMON_LOGGING_HOST_NOT_OWNER);
    CHECK(isaacsimCommonLoggingAttachCarboniteHost(&host, &otherToken) ==
          ISAACSIM_COMMON_LOGGING_HOST_ALREADY_INITIALIZED);
    g_hostState = nullptr;
}
