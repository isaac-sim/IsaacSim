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

#include "isaacsim/common/cuda/Export.h"

#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace cuda
{

/** @brief Opaque CUDA context handle, the driver's `CUcontext`. */
using Context = void*;
/** @brief Opaque CUDA stream handle, the driver's `CUstream` or the runtime's `cudaStream_t`. */
using Stream = void*;
/** @brief Opaque CUDA event handle, the driver's `CUevent` or the runtime's `cudaEvent_t`. */
using Event = void*;
/** @brief Callback that a stream runs on the host, the driver's `CUhostFn`. */
using HostFunction = void (*)(void* userData);

/** @brief Completion state of an event, as reported by @ref CudaRuntime::queryEvent. */
enum class EventStatus
{
    /** @brief All work captured by the event has completed. */
    eComplete,
    /** @brief Work captured by the event is still pending. */
    eNotReady,
    /** @brief The query failed, or the CUDA driver is unavailable. */
    eFailed,
};

/** @brief Where an allocation lives, as reported by the driver. */
struct PointerAttributes
{
    /** @brief Whether the pointer addresses device or managed memory. */
    bool isDevice{ false };
    /** @brief Owning device ordinal, or -1 when the driver does not report one. */
    int device{ -1 };
};

/**
 * @brief Process-wide, runtime-loaded access to the CUDA driver.
 * @details
 * The driver library (`libcuda.so.1` on Linux, `nvcuda.dll` on Windows) is loaded on first use of
 * @ref getInstance, never linked. The NVIDIA display driver installs it where the loader already
 * looks, so it needs no redistributable, RPATH entry, or search-path change. On Windows only the
 * system directory is searched, so a copy planted in the working directory or on `PATH` is never
 * loaded.
 *
 * CUDA is an optional runtime dependency. When the driver cannot be loaded, lacks an entry point,
 * or `cuInit()` fails, @ref isLoaded reports false. Every call that takes a `throwIfInvalid`
 * argument then throws isaacsim::common::exceptions::CudaRuntimeError, or returns false or null,
 * according to that argument. The other calls report the failure in their result: @ref getDeviceCount
 * reports zero, @ref getSymbol and @ref getFunction return null, @ref findDevice and
 * @ref isIntegratedDevice return no value, and @ref queryEvent returns EventStatus::eFailed.
 *
 * No CUDA type appears in this interface: contexts, streams, and events are opaque pointers, and
 * driver result codes are plain integers. A caller that needs an entry point this class does not
 * wrap includes `cuda.h` privately and resolves it with @ref getFunction.
 *
 * Calls that need a context bind one on demand: when the calling thread has none current, they
 * bind device 0's primary context, as the CUDA runtime API does. Primary contexts are the contexts
 * the CUDA runtime uses, so streams, events, and allocations interoperate with any component in the
 * process that uses the runtime API. Each primary context is retained once and never released, and
 * neither the process-wide instance nor the driver library is ever destroyed, so both outlive every
 * static object that still holds CUDA resources.
 *
 * @code{.cpp}
 * auto& runtime = isaacsim::common::cuda::CudaRuntime::getInstance(false);
 * if (runtime.isLoaded() && runtime.getDeviceCount() > 0)
 * {
 *     void* allocation = nullptr;
 *     runtime.allocate(&allocation, 1024);
 *     runtime.deallocate(allocation);
 * }
 * @endcode
 */
class ISAACSIM_COMMON_CUDA_API CudaRuntime
{
public:
    /**
     * @brief Return the process-wide CUDA driver, loading it on first use.
     * @param[in] throwIfInvalid Whether to throw when the driver is unavailable.
     * @return The driver, which reports @ref isLoaded false when it is unavailable.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable and
     *         @p throwIfInvalid is true.
     */
    static CudaRuntime& getInstance(bool throwIfInvalid = true);

    /** @brief Copying is disabled; use the process-wide instance from @ref getInstance. */
    CudaRuntime(const CudaRuntime&) = delete;
    /** @brief Copy assignment is disabled; use the process-wide instance from @ref getInstance. */
    CudaRuntime& operator=(const CudaRuntime&) = delete;

    /**
     * @brief Return whether the driver loaded, resolved every entry point, and initialized.
     * @return True if the driver is usable, false otherwise.
     */
    bool isLoaded() const;

    /**
     * @brief Resolve a driver entry point by its exported name.
     * @details Use the exported name, which for revised entry points carries the `_v2` or `_v3`
     *          suffix that `cuda.h` adds with a macro. For example, request `cuMemAllocPitch_v2`,
     *          not `cuMemAllocPitch`.
     * @param[in] name Exported symbol name.
     * @return The entry point, or null if the driver is unavailable or does not export @p name.
     */
    void* getSymbol(const char* name) const;

    /**
     * @brief Resolve a driver entry point and cast it to @p Function.
     * @tparam Function Function pointer type matching the entry point's `cuda.h` declaration.
     * @param[in] name Exported symbol name; see @ref getSymbol.
     * @return The entry point, or null if the driver is unavailable or does not export @p name.
     */
    template <typename Function>
    Function getFunction(const char* name) const
    {
        return reinterpret_cast<Function>(getSymbol(name));
    }

    /**
     * @brief Describe a driver result code.
     * @param[in] result A `CUresult` value.
     * @return The driver's description, or "unknown error" when it has none.
     */
    std::string getErrorString(int result) const;

    /**
     * @brief Check a driver result code returned by an entry point from @ref getFunction.
     * @param[in] result A `CUresult` value.
     * @param[in] callerName Operation name used in the exception message.
     * @param[in] throwIfInvalid Whether to throw when @p result reports a failure.
     * @return Whether @p result is `CUDA_SUCCESS`.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if @p result reports a failure and
     *         @p throwIfInvalid is true.
     */
    bool checkResult(int result, const char* callerName, bool throwIfInvalid = true) const;

    /**
     * @brief Return the number of CUDA devices.
     * @return The device count, or zero when the driver is unavailable or the query fails.
     */
    size_t getDeviceCount() const;

    /**
     * @brief Find the device ordinal at a PCI bus identifier.
     * @param[in] pciBusId Identifier in `[domain]:[bus]:[device].[function]` form, as NVML reports it.
     * @return The ordinal, or no value if the driver is unavailable or no device matches.
     */
    std::optional<int> findDevice(std::string_view pciBusId) const;

    /**
     * @brief Return whether a device is integrated with, and shares, host memory.
     * @param[in] device Device ordinal.
     * @return The `CU_DEVICE_ATTRIBUTE_INTEGRATED` value, or no value if the query fails.
     */
    std::optional<bool> isIntegratedDevice(int device) const;

    /**
     * @brief Report the calling thread's current device, binding device 0 if no context is current.
     * @param[out] device Receives the device ordinal.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the query succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool getDevice(int* device, bool throwIfInvalid = true) const;

    /**
     * @brief Bind @p device's primary context to the calling thread.
     * @param[in] device Device ordinal.
     * @param[in] throwIfInvalid Whether to throw on failure, including for an ordinal with no device.
     * @return Whether the context is now current.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool setDevice(int device, bool throwIfInvalid = true) const;

    /**
     * @brief Return @p device's primary context, retaining it on first use.
     * @details The context stays retained for the rest of the process; do not release it.
     * @param[in] device Device ordinal.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return The context, or null on failure.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    Context getPrimaryContext(int device, bool throwIfInvalid = true) const;

    /**
     * @brief Make @p context current on the calling thread, keeping the previous one on its stack.
     * @param[in] context Context to bind.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the context is now current.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool pushContext(Context context, bool throwIfInvalid = true) const;

    /**
     * @brief Restore the context that was current before the matching @ref pushContext.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the previous context was restored.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool popContext(bool throwIfInvalid = true) const;

    /**
     * @brief Allocate device memory in the current context.
     * @param[out] devicePointer Receives the allocation.
     * @param[in] size Size in bytes.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the allocation succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool allocate(void** devicePointer, size_t size, bool throwIfInvalid = true) const;

    /**
     * @brief Free memory returned by @ref allocate.
     * @param[in] devicePointer Allocation to free.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the memory was freed.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool deallocate(void* devicePointer, bool throwIfInvalid = true) const;

    /**
     * @brief Copy memory and wait for the copy to finish.
     * @details The driver infers the location of both sides from unified addressing.
     * @param[out] destination Destination host or device pointer.
     * @param[in] source Source host or device pointer.
     * @param[in] size Size in bytes.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the copy succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool copy(void* destination, const void* source, size_t size, bool throwIfInvalid = true) const;

    /**
     * @brief Queue a copy on @p stream; locations are inferred as in @ref copy.
     * @param[out] destination Destination host or device pointer.
     * @param[in] source Source host or device pointer.
     * @param[in] size Size in bytes.
     * @param[in] stream Stream that orders the copy.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the copy was queued.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool copyAsync(void* destination, const void* source, size_t size, Stream stream, bool throwIfInvalid = true) const;

    /**
     * @brief Set every byte of device memory to @p value.
     * @param[out] devicePointer Memory to fill.
     * @param[in] value Byte value; only the low 8 bits are used.
     * @param[in] size Size in bytes.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the memory was filled.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool fill(void* devicePointer, int value, size_t size, bool throwIfInvalid = true) const;

    /**
     * @brief Create an event in the current context.
     * @param[out] event Receives the event.
     * @param[in] flags `CUevent_flags` bits, for example `CU_EVENT_DISABLE_TIMING`.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the event was created.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool createEvent(Event* event, unsigned int flags, bool throwIfInvalid = true) const;

    /**
     * @brief Destroy an event.
     * @param[in] event Event to destroy.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the event was destroyed.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool destroyEvent(Event event, bool throwIfInvalid = true) const;

    /**
     * @brief Capture the work queued on @p stream in @p event.
     * @param[in] event Event to record.
     * @param[in] stream Stream whose queued work the event captures.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the event was recorded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool recordEvent(Event event, Stream stream, bool throwIfInvalid = true) const;

    /**
     * @brief Report whether the work captured by @p event has completed, without blocking.
     * @param[in] event Event to query.
     * @return The completion state; EventStatus::eFailed if the query fails or the driver is unavailable.
     *         This function never throws for a failed query.
     */
    EventStatus queryEvent(Event event) const;

    /**
     * @brief Block the calling thread until the work captured by @p event completes.
     * @param[in] event Event to wait for.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the wait succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool synchronizeEvent(Event event, bool throwIfInvalid = true) const;

    /**
     * @brief Make @p stream wait for @p event before running later work.
     * @param[in] stream Stream that waits.
     * @param[in] event Event to wait for.
     * @param[in] flags `CUevent_wait_flags` bits; pass 0 for the default.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the wait was queued.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool waitEvent(Stream stream, Event event, unsigned int flags, bool throwIfInvalid = true) const;

    /**
     * @brief Create a stream in the current context.
     * @param[out] stream Receives the stream.
     * @param[in] flags `CUstream_flags` bits, for example `CU_STREAM_NON_BLOCKING`.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the stream was created.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool createStream(Stream* stream, unsigned int flags, bool throwIfInvalid = true) const;

    /**
     * @brief Destroy a stream.
     * @param[in] stream Stream to destroy.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the stream was destroyed.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool destroyStream(Stream stream, bool throwIfInvalid = true) const;

    /**
     * @brief Block the calling thread until all work queued on @p stream completes.
     * @param[in] stream Stream to wait for.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the wait succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool synchronizeStream(Stream stream, bool throwIfInvalid = true) const;

    /**
     * @brief Report the device that owns @p stream, without changing the current context.
     * @param[in] stream Stream to query.
     * @param[out] device Receives the device ordinal.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the query succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool getStreamDevice(Stream stream, int* device, bool throwIfInvalid = true) const;

    /**
     * @brief Queue a host callback on @p stream.
     * @param[in] stream Stream that orders the callback.
     * @param[in] function Callback to run; it must not call CUDA.
     * @param[in] userData Argument passed to @p function.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the callback was queued.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool launchHostFunction(Stream stream, HostFunction function, void* userData, bool throwIfInvalid = true) const;

    /**
     * @brief Report whether @p pointer addresses device memory, and on which device.
     * @details The driver rejects a host pointer it never registered rather than describing it, so
     *          that query fails; @p attributes is cleared on every failure, which a caller passing
     *          `throwIfInvalid = false` reads as "not device memory".
     * @param[out] attributes Receives the pointer's location.
     * @param[in] pointer Pointer to query.
     * @param[in] throwIfInvalid Whether to throw on failure.
     * @return Whether the query succeeded.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the driver is unavailable or the call fails, and
     *         @p throwIfInvalid is true.
     */
    bool getPointerAttributes(PointerAttributes* attributes, const void* pointer, bool throwIfInvalid = true) const;

protected:
    /**
     * @brief Load the driver from the first of @p driverLibraries that loads.
     * @details Only @ref getInstance and tests construct this class.
     * @param[in] driverLibraries Library names or paths to try in order.
     */
    explicit CudaRuntime(const std::vector<std::filesystem::path>& driverLibraries);
    ~CudaRuntime();

private:
    class Driver;

    bool _ensureContext(const char* callerName, bool throwIfInvalid) const;
    bool _reportUnavailable(const char* callerName, bool throwIfInvalid) const;

    std::unique_ptr<Driver> m_driver;
};

} // namespace cuda
} // namespace common
} // namespace isaacsim
