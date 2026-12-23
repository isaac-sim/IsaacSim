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

// The helper is internal to the library and not exported, so the test compiles its own copy.
#include "../../src/details/CudaReadiness.cpp"

#include "../../src/details/CudaReadiness.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <string>

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
using isaacsim::usd::ovstage::details::CudaReadiness;

TEST_SUITE("CudaReadiness")
{
    TEST_CASE("Empty dependencies need no CUDA driver")
    {
        CudaReadiness readiness;
        CHECK(readiness.wait(-1, ovstage_cuda_sync_t{ 0, 0 }).hasValue());
    }

    TEST_CASE("Dependencies require a valid device")
    {
        CudaReadiness readiness;
        auto waited = readiness.wait(-1, ovstage_cuda_sync_t{ 1, 0 });
        REQUIRE_FALSE(waited.hasValue());
        CHECK_EQ(waited.getError().code, interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("The default stream is drained on its device")
    {
        if (!array::Device::Cuda(0).isAvailable())
        {
            MESSAGE("No CUDA device; skipping");
            return;
        }
        CudaReadiness readiness;
        // OVStage encodes the default stream as one.
        auto waited = readiness.wait(0, ovstage_cuda_sync_t{ 1, 0 });
        CHECK_MESSAGE(waited.hasValue(), (waited.hasValue() ? std::string() : waited.getError().message));
    }

    TEST_CASE("Waiting on the default stream restores the caller's context")
    {
        if (!array::Device::Cuda(0).isAvailable())
        {
            MESSAGE("No CUDA device; skipping");
            return;
        }
        const auto& runtime = isaacsim::common::cuda::CudaRuntime::getInstance();
        using GetContext = int (*)(void**);
        using SetContext = int (*)(void*);
        const auto getContext = runtime.getFunction<GetContext>("cuCtxGetCurrent");
        const auto setContext = runtime.getFunction<SetContext>("cuCtxSetCurrent");
        REQUIRE(getContext);
        REQUIRE(setContext);
        CudaReadiness readiness;
        void* before = nullptr;
        REQUIRE(setContext(nullptr) == 0);
        REQUIRE(readiness.wait(0, ovstage_cuda_sync_t{ 1, 0 }).hasValue());
        // The per-thread default stream also resolves in the primary context, not the caller's.
        REQUIRE(readiness.wait(0, ovstage_cuda_sync_t{ 2, 0 }).hasValue());
        void* after = reinterpret_cast<void*>(1);
        REQUIRE(getContext(&after) == 0);
        CHECK(after == before);

        void* primary = runtime.getPrimaryContext(0);
        REQUIRE(setContext(primary) == 0);
        REQUIRE(readiness.wait(0, ovstage_cuda_sync_t{ 1, 0 }).hasValue());
        REQUIRE(getContext(&after) == 0);
        CHECK(after == primary);
        setContext(nullptr);
    }
}
