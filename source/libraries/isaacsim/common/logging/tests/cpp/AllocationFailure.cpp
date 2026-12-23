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

#include <doctest/doctest.h>

#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <new>

namespace
{

std::atomic<bool> g_failNextAllocation{ false };

} // namespace

// This executable runs separately so allocation failure cannot affect another test.
void* operator new(std::size_t size)
{
    if (g_failNextAllocation.exchange(false))
    {
        throw std::bad_alloc();
    }
    if (void* memory = std::malloc(size == 0 ? 1 : size))
    {
        return memory;
    }
    throw std::bad_alloc();
}

void operator delete(void* memory) noexcept
{
    std::free(memory);
}

void operator delete(void* memory, std::size_t) noexcept
{
    std::free(memory);
}

TEST_CASE("Channel conversion allocation failure preserves the no-throw contract")
{
    using namespace isaacsim::common::logging;
    GlobalLoggingConfiguration configuration;
    ChannelLoggingConfiguration channel;
    channel.channel = "isaacsim.test.allocation";
    configuration.channels.push_back(channel);
    g_failNextAllocation = true;
    const ConfigureResult result = configureGlobalLogging(configuration);
    const bool failureWasInjected = !g_failNextAllocation.exchange(false);
    CHECK(failureWasInjected);
    CHECK(result == ConfigureResult::eBackendUnavailable);
    CHECK(configureGlobalLogging(configuration) == ConfigureResult::eSuccess);
}
