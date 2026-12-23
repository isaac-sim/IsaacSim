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

#include <doctest/doctest.h>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>

#include <cstddef>
#include <cuda.h>
#include <optional>
#include <vector>

using namespace isaacsim::common::cuda;
using isaacsim::common::exceptions::CudaRuntimeError;

namespace
{

/** @brief A driver whose library cannot be found, standing in for a host without CUDA. */
class MissingDriver : public CudaRuntime
{
public:
    MissingDriver() : CudaRuntime({ "isaacsim-missing-cuda-driver-library" })
    {
    }
};

bool hasDevice()
{
    const auto& runtime = CudaRuntime::getInstance(/*throwIfInvalid=*/false);
    return runtime.isLoaded() && runtime.getDeviceCount() > 0;
}

} // namespace

TEST_SUITE("CudaRuntime")
{
    TEST_CASE("an unavailable driver reports every call without crashing")
    {
        const MissingDriver runtime;
        CHECK_UNARY_FALSE(runtime.isLoaded());
        CHECK_EQ(runtime.getDeviceCount(), 0);
        CHECK_EQ(runtime.getSymbol("cuInit"), nullptr);
        CHECK_EQ(runtime.getFunction<decltype(&cuInit)>("cuInit"), nullptr);
        CHECK_UNARY_FALSE(runtime.findDevice("0000:01:00.0").has_value());
        CHECK_UNARY_FALSE(runtime.isIntegratedDevice(0).has_value());
        CHECK_EQ(runtime.getErrorString(CUDA_ERROR_INVALID_VALUE), "unknown error");
        CHECK_EQ(runtime.queryEvent(nullptr), EventStatus::eFailed);

        void* allocation = nullptr;
        CHECK_THROWS_AS(runtime.allocate(&allocation, 16), CudaRuntimeError);
        CHECK_UNARY_FALSE(runtime.allocate(&allocation, 16, /*throwIfInvalid=*/false));
        CHECK_EQ(allocation, nullptr);
        CHECK_THROWS_AS(runtime.setDevice(0), CudaRuntimeError);
        CHECK_UNARY_FALSE(runtime.setDevice(0, /*throwIfInvalid=*/false));
        CHECK_EQ(runtime.getPrimaryContext(0, /*throwIfInvalid=*/false), nullptr);
        CHECK_UNARY_FALSE(runtime.pushContext(nullptr, /*throwIfInvalid=*/false));
        CHECK_UNARY_FALSE(runtime.popContext(/*throwIfInvalid=*/false));

        PointerAttributes attributes{ true, 3 };
        CHECK_UNARY_FALSE(runtime.getPointerAttributes(&attributes, &allocation, /*throwIfInvalid=*/false));
        CHECK_UNARY_FALSE(attributes.isDevice);
        CHECK_EQ(attributes.device, -1);
    }

    TEST_CASE("getInstance() throws only when asked to and the driver is unavailable")
    {
        auto& runtime = CudaRuntime::getInstance(/*throwIfInvalid=*/false);
        if (runtime.isLoaded())
        {
            CHECK_EQ(&CudaRuntime::getInstance(), &runtime);
        }
        else
        {
            CHECK_THROWS_AS(CudaRuntime::getInstance(), CudaRuntimeError);
        }
    }

    TEST_CASE("checkResult() describes a driver failure")
    {
        const auto& runtime = CudaRuntime::getInstance(/*throwIfInvalid=*/false);
        CHECK_UNARY(runtime.checkResult(CUDA_SUCCESS, "test"));
        CHECK_UNARY_FALSE(runtime.checkResult(CUDA_ERROR_INVALID_VALUE, "test", /*throwIfInvalid=*/false));
        try
        {
            runtime.checkResult(CUDA_ERROR_INVALID_VALUE, "test");
            FAIL("checkResult() did not throw");
        }
        catch (const CudaRuntimeError& error)
        {
            CHECK_EQ(error.getErrorCode(), std::optional<int>(CUDA_ERROR_INVALID_VALUE));
        }
    }

    TEST_CASE("getFunction() resolves an entry point the class does not wrap")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }
        const auto& runtime = CudaRuntime::getInstance();
        const auto getVersion = runtime.getFunction<decltype(&cuDriverGetVersion)>("cuDriverGetVersion");
        REQUIRE(getVersion != nullptr);
        int version = 0;
        CHECK_UNARY(runtime.checkResult(getVersion(&version), "cuDriverGetVersion"));
        CHECK(version > 0);
        CHECK_EQ(runtime.getSymbol("isaacsimMissingCudaEntryPoint"), nullptr);
    }

    TEST_CASE("getDevice() binds a context without an explicit device selection")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        // The runtime API defaulted an unselected thread to device 0 and created its primary context
        // on demand; driver calls instead fail with CUDA_ERROR_INVALID_CONTEXT unless one is bound.
        // Nothing here selects a device first, so this only passes if the binding is implicit.
        int device = -1;
        CHECK_UNARY(CudaRuntime::getInstance().getDevice(&device));
        CHECK(device >= 0);
    }

    TEST_CASE("allocate() succeeds without an explicit device selection")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        const auto& runtime = CudaRuntime::getInstance();
        void* allocation = nullptr;
        REQUIRE_UNARY(runtime.allocate(&allocation, 128));
        CHECK(allocation != nullptr);
        CHECK_UNARY(runtime.fill(allocation, 0x5a, 128));
        std::vector<unsigned char> host(128);
        CHECK_UNARY(runtime.copy(host.data(), allocation, host.size()));
        CHECK_EQ(host.front(), 0x5a);
        CHECK_EQ(host.back(), 0x5a);
        CHECK_UNARY(runtime.deallocate(allocation));
    }

    TEST_CASE("setDevice() reports a nonexistent ordinal as an invalid device")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        const auto& runtime = CudaRuntime::getInstance();
        const int missing = static_cast<int>(runtime.getDeviceCount()) + 16;

        // The failure has to keep describing the ordinal. Retaining the primary context is what
        // fails here, and reporting that as "the driver was not loaded" would send a caller looking
        // for a broken installation instead of a bad device index.
        CHECK_THROWS_AS(runtime.setDevice(missing), CudaRuntimeError);
        CHECK_UNARY_FALSE(runtime.setDevice(missing, /*throwIfInvalid=*/false));

        // The thread's binding must survive a rejected selection.
        int device = -1;
        CHECK_UNARY(runtime.getDevice(&device));
        CHECK(device >= 0);
    }

    TEST_CASE("pushContext() and popContext() restore the previous binding")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        const auto& runtime = CudaRuntime::getInstance();
        const auto getCurrent = runtime.getFunction<decltype(&cuCtxGetCurrent)>("cuCtxGetCurrent");
        const auto setCurrent = runtime.getFunction<decltype(&cuCtxSetCurrent)>("cuCtxSetCurrent");
        REQUIRE(getCurrent != nullptr);
        REQUIRE(setCurrent != nullptr);
        const Context primary = runtime.getPrimaryContext(0);
        REQUIRE(primary != nullptr);
        CHECK_EQ(runtime.getPrimaryContext(0), primary);

        REQUIRE_EQ(setCurrent(nullptr), CUDA_SUCCESS);
        REQUIRE_UNARY(runtime.pushContext(primary));
        CUcontext current = nullptr;
        CHECK_EQ(getCurrent(&current), CUDA_SUCCESS);
        CHECK_EQ(static_cast<Context>(current), primary);
        CHECK_UNARY(runtime.popContext());
        CHECK_EQ(getCurrent(&current), CUDA_SUCCESS);
        CHECK_EQ(current, nullptr);
    }

    TEST_CASE("getPointerAttributes() distinguishes device memory from host memory")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        const auto& runtime = CudaRuntime::getInstance();

        SUBCASE("device allocation reports its owning ordinal")
        {
            void* allocation = nullptr;
            REQUIRE_UNARY(runtime.allocate(&allocation, 64));
            PointerAttributes attributes{};
            CHECK_UNARY(runtime.getPointerAttributes(&attributes, allocation));
            CHECK_UNARY(attributes.isDevice);
            CHECK(attributes.device >= 0);
            CHECK_UNARY(runtime.deallocate(allocation));
        }

        SUBCASE("unregistered host allocation is not device memory")
        {
            // The driver rejects a pointer it never saw rather than describing it as host memory, so
            // the query fails; callers read that as "not device memory" and the fields stay cleared.
            std::vector<std::byte> host(64);
            PointerAttributes attributes{};
            CHECK_UNARY_FALSE(runtime.getPointerAttributes(&attributes, host.data(), /*throwIfInvalid=*/false));
            CHECK_UNARY_FALSE(attributes.isDevice);
        }
    }

    TEST_CASE("streams and events order work and report completion")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        const auto& runtime = CudaRuntime::getInstance();
        Stream stream = nullptr;
        REQUIRE_UNARY(runtime.createStream(&stream, CU_STREAM_NON_BLOCKING));

        int before = -1;
        REQUIRE_UNARY(runtime.getDevice(&before));
        int streamDevice = -1;
        CHECK_UNARY(runtime.getStreamDevice(stream, &streamDevice));
        CHECK_EQ(streamDevice, before);
        // Callers treat this as a pure query, so the current device must be unchanged.
        int after = -1;
        CHECK_UNARY(runtime.getDevice(&after));
        CHECK_EQ(after, before);

        bool called = false;
        CHECK_UNARY(runtime.launchHostFunction(
            stream, [](void* userData) { *static_cast<bool*>(userData) = true; }, &called));

        Event event = nullptr;
        REQUIRE_UNARY(runtime.createEvent(&event, CU_EVENT_DISABLE_TIMING));
        CHECK_UNARY(runtime.recordEvent(event, stream));
        CHECK_UNARY(runtime.waitEvent(nullptr, event, 0));
        CHECK_UNARY(runtime.synchronizeEvent(event));
        CHECK_EQ(runtime.queryEvent(event), EventStatus::eComplete);
        CHECK_UNARY(runtime.synchronizeStream(stream));
        CHECK_UNARY(called);

        std::vector<unsigned char> source(32, 7);
        std::vector<unsigned char> destination(32, 0);
        void* allocation = nullptr;
        REQUIRE_UNARY(runtime.allocate(&allocation, source.size()));
        CHECK_UNARY(runtime.copyAsync(allocation, source.data(), source.size(), stream));
        CHECK_UNARY(runtime.copyAsync(destination.data(), allocation, destination.size(), stream));
        CHECK_UNARY(runtime.synchronizeStream(stream));
        CHECK_EQ(destination, source);

        CHECK_UNARY(runtime.deallocate(allocation));
        CHECK_UNARY(runtime.destroyEvent(event));
        CHECK_UNARY(runtime.destroyStream(stream));
    }

    TEST_CASE("device queries describe each device")
    {
        if (!hasDevice())
        {
            MESSAGE("Skipping: no CUDA device available");
            return;
        }

        const auto& runtime = CudaRuntime::getInstance();
        CHECK_UNARY(runtime.isIntegratedDevice(0).has_value());
        CHECK_UNARY_FALSE(runtime.isIntegratedDevice(static_cast<int>(runtime.getDeviceCount()) + 16).has_value());
        CHECK_UNARY_FALSE(runtime.findDevice("not-a-bus-id").has_value());

        const auto getBusId = runtime.getFunction<decltype(&cuDeviceGetPCIBusId)>("cuDeviceGetPCIBusId");
        REQUIRE(getBusId != nullptr);
        char busId[32] = {};
        REQUIRE_UNARY(runtime.checkResult(getBusId(busId, sizeof(busId), 0), "cuDeviceGetPCIBusId"));
        CHECK_EQ(runtime.findDevice(busId), 0);
    }
}
