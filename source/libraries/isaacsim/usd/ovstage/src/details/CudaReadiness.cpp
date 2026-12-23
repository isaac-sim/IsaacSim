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

#include "CudaReadiness.hpp"

#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <string>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

namespace interfaces = isaacsim::common::interfaces;
namespace cuda = isaacsim::common::cuda;

namespace
{

/** @brief OVStage's encoding of the legacy default stream, which is also the driver's CU_STREAM_LEGACY handle. */
constexpr uintptr_t g_kLegacyDefaultStream = 1;

/** @brief The CUDA per-thread default stream pseudo-handle, CU_STREAM_PER_THREAD. */
constexpr uintptr_t g_kPerThreadDefaultStream = 2;

/**
 * @brief The driver's `cuStreamSynchronize` and `cuEventSynchronize` signature.
 * @details CUresult is an int whose success value is zero, and streams and events are pointers. Streams and events of
 * the runtime API are driver handles, so the driver can wait for them. Both entry points wait without a current
 * context, which the wrapped CudaRuntime calls would bind.
 */
using Synchronize = int (*)(void*);

interfaces::Status makeError(int code, const std::string& message, const char* operation)
{
    return { interfaces::StatusCode::eInternalError,
             std::string(operation) + ": " + message,
             { { "operation", std::string(operation) }, { "cuda.code", static_cast<int64_t>(code) } } };
}

interfaces::Status makeError(const cuda::CudaRuntime& runtime, int code, const char* operation)
{
    return makeError(code, runtime.getErrorString(code), operation);
}

/** @brief The synchronization entry points, resolved once per process; null when the driver is unavailable. */
struct Waits
{
    Synchronize stream{ nullptr };
    Synchronize event{ nullptr };
};

const Waits& getWaits()
{
    static const Waits s_kWaits = []
    {
        const auto& runtime = cuda::CudaRuntime::getInstance(/*throwIfInvalid=*/false);
        return Waits{ runtime.getFunction<Synchronize>("cuStreamSynchronize"),
                      runtime.getFunction<Synchronize>("cuEventSynchronize") };
    }();
    return s_kWaits;
}

/** @brief Binds a context to the calling thread for the scope, restoring the previous one on exit. */
class ContextScope
{
public:
    ContextScope(const cuda::CudaRuntime& runtime, cuda::Context context) : m_runtime(runtime)
    {
        m_runtime.pushContext(context);
    }
    ~ContextScope()
    {
        m_runtime.popContext(/*throwIfInvalid=*/false);
    }
    ContextScope(const ContextScope&) = delete;
    ContextScope& operator=(const ContextScope&) = delete;

private:
    const cuda::CudaRuntime& m_runtime;
};

} // namespace

interfaces::Result<void> CudaReadiness::wait(int device, ovstage_cuda_sync_t dependencies) const
{
    if (!dependencies.stream && !dependencies.wait_event)
    {
        return {};
    }
    if (device < 0)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "CUDA readiness requires a valid device", {} });
    }
    const auto& runtime = cuda::CudaRuntime::getInstance(/*throwIfInvalid=*/false);
    const auto& waits = getWaits();
    const auto waitStream = waits.stream;
    const auto waitEvent = waits.event;
    if (!waitStream || !waitEvent)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInternalError, "The CUDA driver is unavailable", {} });
    }
    int status = 0;
    // Event and explicit stream handles carry their own context.
    if (dependencies.wait_event && (status = waitEvent(reinterpret_cast<void*>(dependencies.wait_event))) != 0)
    {
        return interfaces::Unexpected(makeError(runtime, status, "cuEventSynchronize"));
    }
    const bool defaultStream =
        dependencies.stream == g_kLegacyDefaultStream || dependencies.stream == g_kPerThreadDefaultStream;
    if (dependencies.stream && !defaultStream && (status = waitStream(reinterpret_cast<void*>(dependencies.stream))) != 0)
    {
        return interfaces::Unexpected(makeError(runtime, status, "cuStreamSynchronize"));
    }
    if (!defaultStream)
    {
        return {};
    }
    // A default stream belongs to the current context, so wait in the device's primary context, the one the CUDA
    // runtime uses, and restore the calling thread's context afterwards.
    cuda::Context context = nullptr;
    try
    {
        context = runtime.getPrimaryContext(device);
    }
    catch (const common::exceptions::CudaRuntimeError& error)
    {
        return interfaces::Unexpected(
            makeError(error.getErrorCode().value_or(-1), error.what(), "cuDevicePrimaryCtxRetain"));
    }
    try
    {
        const ContextScope scope(runtime, context);
        // The driver accepts the default stream pseudo-handles directly.
        if ((status = waitStream(reinterpret_cast<void*>(dependencies.stream))) != 0)
        {
            return interfaces::Unexpected(makeError(runtime, status, "cuStreamSynchronize"));
        }
    }
    catch (const common::exceptions::CudaRuntimeError& error)
    {
        return interfaces::Unexpected(makeError(error.getErrorCode().value_or(-1), error.what(), "cuCtxPushCurrent"));
    }
    return {};
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
