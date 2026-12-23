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

#include "isaacsim/common/cuda/CudaRuntime.hpp"

#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <cstddef>
#include <cuda.h>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace cuda
{

namespace
{

#if defined(_WIN32)
// The driver's own module name. Unlike the CUDA runtime redistributable, this is installed by the
// display driver into the system directory, so the search is restricted to it and a copy planted
// in the working directory or on PATH is never loaded.
const std::vector<std::filesystem::path> g_kDriverLibraries = { "nvcuda.dll" };
#else
// The soname the NVIDIA driver installs is `libcuda.so.1`; the unsuffixed name is a development
// symlink that only a full toolkit install provides. Trying the soname first also means that when
// another component in the process (Warp, for one) has already loaded the driver, the loader
// resolves this to the object it already mapped instead of searching the filesystem at all.
const std::vector<std::filesystem::path> g_kDriverLibraries = { "libcuda.so.1", "libcuda.so" };
#endif

// CUdeviceptr is an integer handle rather than a pointer. Under unified addressing it holds the same
// numeric value as the host-side pointer, which is what makes the casts below sound.
CUdeviceptr toDevicePointer(const void* pointer)
{
    return reinterpret_cast<CUdeviceptr>(pointer);
}

} // namespace

/**
 * @brief The loaded driver library, its entry points, and the retained primary contexts.
 * @details Each member's type comes from `cuda.h`, where a macro redirects every revised entry point
 *          to its `_v2` name. Loading resolves those exported names explicitly: resolving by string
 *          bypasses the macro, and the superseded entry points are still exported under their
 *          original ABI. v1 `cuMemAlloc` takes a 32-bit `CUdeviceptr_v1*`, so calling it through
 *          the 64-bit signature would fill only half of the returned pointer.
 */
class CudaRuntime::Driver
{
public:
    explicit Driver(const std::vector<std::filesystem::path>& candidates)
    {
        system::LoadOptions options;
        options.binding = system::SymbolBinding::eLazy;
        options.search = system::SearchPolicy::eSystemDirectory;
        m_library = system::SharedLibrary::openFirst(candidates, options);
        if (!m_library.isLoaded())
        {
            return;
        }
        // The module stays mapped even if it proves unusable below. See ~CudaRuntime().
        m_library.keepLoaded();

        // Every entry point is mandatory: a driver missing any of them is not one this library can
        // work against, so it is treated as absent rather than left partially usable.
        bool resolved = true;
        const auto load = [this, &resolved](auto& function, const char* name)
        {
            function = reinterpret_cast<std::remove_reference_t<decltype(function)>>(m_library.getSymbol(name));
            resolved = resolved && function != nullptr;
        };
        load(m_initialize, "cuInit");
        load(m_getErrorString, "cuGetErrorString");
        load(m_getDeviceCount, "cuDeviceGetCount");
        load(m_getDevice, "cuDeviceGet");
        load(m_getDeviceByPciBusId, "cuDeviceGetByPCIBusId");
        load(m_getDeviceAttribute, "cuDeviceGetAttribute");
        load(m_retainPrimaryContext, "cuDevicePrimaryCtxRetain");
        load(m_getCurrentContext, "cuCtxGetCurrent");
        load(m_setCurrentContext, "cuCtxSetCurrent");
        load(m_pushContext, "cuCtxPushCurrent_v2");
        load(m_popContext, "cuCtxPopCurrent_v2");
        load(m_getContextDevice, "cuCtxGetDevice");
        load(m_allocate, "cuMemAlloc_v2");
        load(m_deallocate, "cuMemFree_v2");
        load(m_copy, "cuMemcpy");
        load(m_copyAsync, "cuMemcpyAsync");
        load(m_fill, "cuMemsetD8_v2");
        load(m_createEvent, "cuEventCreate");
        load(m_destroyEvent, "cuEventDestroy_v2");
        load(m_recordEvent, "cuEventRecord");
        load(m_queryEvent, "cuEventQuery");
        load(m_synchronizeEvent, "cuEventSynchronize");
        load(m_waitEvent, "cuStreamWaitEvent");
        load(m_createStream, "cuStreamCreate");
        load(m_destroyStream, "cuStreamDestroy_v2");
        load(m_synchronizeStream, "cuStreamSynchronize");
        load(m_getStreamContext, "cuStreamGetCtx");
        load(m_launchHostFunction, "cuLaunchHostFunc");
        load(m_getPointerAttribute, "cuPointerGetAttribute");

        m_getStreamDevice = reinterpret_cast<decltype(m_getStreamDevice)>(m_library.getSymbol("cuStreamGetDevice"));

        // A driver that loads but cannot initialize (no GPU present, or a version mismatch) is
        // equally unusable; leaving the flag unset keeps every later call on the unavailable path.
        m_loaded = resolved && m_initialize(0) == CUDA_SUCCESS;
    }

    CUcontext getPrimaryContext(int device, CUresult* status)
    {
        *status = CUDA_SUCCESS;
        const std::lock_guard<std::mutex> guard(m_contextMutex);
        const auto cached = m_primaryContexts.find(device);
        if (cached != m_primaryContexts.end())
        {
            return cached->second;
        }

        CUdevice handle{};
        *status = m_getDevice(&handle, device);
        if (*status != CUDA_SUCCESS)
        {
            return nullptr;
        }
        CUcontext context{};
        *status = m_retainPrimaryContext(&context, handle);
        if (*status != CUDA_SUCCESS)
        {
            return nullptr;
        }
        m_primaryContexts.emplace(device, context);
        return context;
    }

private:
    // CudaRuntime calls the entry points directly and reads the load state.
    friend class CudaRuntime;

    system::SharedLibrary m_library;
    bool m_loaded{ false };

    decltype(&cuInit) m_initialize{ nullptr };
    decltype(&cuGetErrorString) m_getErrorString{ nullptr };
    decltype(&cuDeviceGetCount) m_getDeviceCount{ nullptr };
    decltype(&cuDeviceGet) m_getDevice{ nullptr };
    decltype(&cuDeviceGetByPCIBusId) m_getDeviceByPciBusId{ nullptr };
    decltype(&cuDeviceGetAttribute) m_getDeviceAttribute{ nullptr };
    decltype(&cuDevicePrimaryCtxRetain) m_retainPrimaryContext{ nullptr };
    decltype(&cuCtxGetCurrent) m_getCurrentContext{ nullptr };
    decltype(&cuCtxSetCurrent) m_setCurrentContext{ nullptr };
    decltype(&cuCtxPushCurrent) m_pushContext{ nullptr };
    decltype(&cuCtxPopCurrent) m_popContext{ nullptr };
    decltype(&cuCtxGetDevice) m_getContextDevice{ nullptr };
    decltype(&cuMemAlloc) m_allocate{ nullptr };
    decltype(&cuMemFree) m_deallocate{ nullptr };
    decltype(&cuMemcpy) m_copy{ nullptr };
    decltype(&cuMemcpyAsync) m_copyAsync{ nullptr };
    decltype(&cuMemsetD8) m_fill{ nullptr };
    decltype(&cuEventCreate) m_createEvent{ nullptr };
    decltype(&cuEventDestroy) m_destroyEvent{ nullptr };
    decltype(&cuEventRecord) m_recordEvent{ nullptr };
    decltype(&cuEventQuery) m_queryEvent{ nullptr };
    decltype(&cuEventSynchronize) m_synchronizeEvent{ nullptr };
    decltype(&cuStreamWaitEvent) m_waitEvent{ nullptr };
    decltype(&cuStreamCreate) m_createStream{ nullptr };
    decltype(&cuStreamDestroy) m_destroyStream{ nullptr };
    decltype(&cuStreamSynchronize) m_synchronizeStream{ nullptr };
    // Optional: drivers before CUDA 12.8 lack it, and getStreamDevice() falls back to the stream's context.
    decltype(&cuStreamGetDevice) m_getStreamDevice{ nullptr };
    decltype(&cuStreamGetCtx) m_getStreamContext{ nullptr };
    decltype(&cuLaunchHostFunc) m_launchHostFunction{ nullptr };
    decltype(&cuPointerGetAttribute) m_getPointerAttribute{ nullptr };

    // Primary contexts are retained once per device and never released: the retain count is what
    // keeps the context alive, and dropping it during static destruction would race teardown in any
    // other component still holding CUDA objects. They are cached because retaining sits on the
    // allocation path, which runs per array.
    std::mutex m_contextMutex;
    std::unordered_map<int, CUcontext> m_primaryContexts;
};

CudaRuntime& CudaRuntime::getInstance(bool throwIfInvalid)
{
    // Never destroyed: destructors of other static objects, such as Array storage, may still call into the driver
    // during static teardown, after a function-local instance would already be gone.
    static CudaRuntime& s_instance = *new CudaRuntime(g_kDriverLibraries);
    if (!s_instance.isLoaded() && throwIfInvalid)
    {
        throw exceptions::CudaRuntimeError("CudaRuntime::getInstance", "the CUDA driver was not loaded");
    }
    return s_instance;
}

CudaRuntime::CudaRuntime(const std::vector<std::filesystem::path>& driverLibraries)
    : m_driver(std::make_unique<Driver>(driverLibraries))
{
}

// The driver module is deliberately left loaded. The process-wide instance is destroyed during
// static teardown, by which point the retained primary contexts, and any stream or event that other
// static objects still hold, are live and owned by the very module an unload would evict.
CudaRuntime::~CudaRuntime() = default;

bool CudaRuntime::isLoaded() const
{
    return m_driver->m_loaded;
}

void* CudaRuntime::getSymbol(const char* name) const
{
    return isLoaded() ? m_driver->m_library.getSymbol(name) : nullptr;
}

std::string CudaRuntime::getErrorString(int result) const
{
    const char* description = nullptr;
    if (!m_driver->m_getErrorString ||
        m_driver->m_getErrorString(static_cast<CUresult>(result), &description) != CUDA_SUCCESS || !description)
    {
        return "unknown error";
    }
    return description;
}

bool CudaRuntime::checkResult(int result, const char* callerName, bool throwIfInvalid) const
{
    if (result == CUDA_SUCCESS)
    {
        return true;
    }
    if (throwIfInvalid)
    {
        throw exceptions::CudaRuntimeError(
            std::string("CudaRuntime::") + callerName, getErrorString(result), static_cast<int>(result));
    }
    return false;
}

bool CudaRuntime::_reportUnavailable(const char* callerName, bool throwIfInvalid) const
{
    if (throwIfInvalid)
    {
        throw exceptions::CudaRuntimeError(std::string("CudaRuntime::") + callerName, "CUDA driver was not loaded");
    }
    return false;
}

bool CudaRuntime::_ensureContext(const char* callerName, bool throwIfInvalid) const
{
    if (!isLoaded())
    {
        return _reportUnavailable(callerName, throwIfInvalid);
    }

    CUcontext current{};
    if (m_driver->m_getCurrentContext(&current) == CUDA_SUCCESS && current != nullptr)
    {
        return true;
    }

    // No context bound yet on this thread. The runtime API would have created device 0's primary
    // context here, so do the same rather than failing a first call that never named a device.
    CUresult status = CUDA_SUCCESS;
    CUcontext context = m_driver->getPrimaryContext(0, &status);
    if (!context)
    {
        return checkResult(status, callerName, throwIfInvalid);
    }
    return checkResult(m_driver->m_setCurrentContext(context), callerName, throwIfInvalid);
}

size_t CudaRuntime::getDeviceCount() const
{
    if (!isLoaded())
    {
        return 0;
    }
    int count = 0;
    if (m_driver->m_getDeviceCount(&count) != CUDA_SUCCESS || count < 0)
    {
        return 0;
    }
    return static_cast<size_t>(count);
}

std::optional<int> CudaRuntime::findDevice(std::string_view pciBusId) const
{
    if (!isLoaded())
    {
        return std::nullopt;
    }
    const std::string identifier(pciBusId);
    CUdevice device{};
    if (m_driver->m_getDeviceByPciBusId(&device, identifier.c_str()) != CUDA_SUCCESS)
    {
        return std::nullopt;
    }
    return static_cast<int>(device);
}

std::optional<bool> CudaRuntime::isIntegratedDevice(int device) const
{
    if (!isLoaded())
    {
        return std::nullopt;
    }
    CUdevice handle{};
    int integrated = 0;
    if (m_driver->m_getDevice(&handle, device) != CUDA_SUCCESS ||
        m_driver->m_getDeviceAttribute(&integrated, CU_DEVICE_ATTRIBUTE_INTEGRATED, handle) != CUDA_SUCCESS)
    {
        return std::nullopt;
    }
    return integrated != 0;
}

bool CudaRuntime::getDevice(int* device, bool throwIfInvalid) const
{
    if (!_ensureContext("getDevice", throwIfInvalid))
    {
        return false;
    }
    CUdevice handle{};
    if (!checkResult(m_driver->m_getContextDevice(&handle), "getDevice", throwIfInvalid))
    {
        return false;
    }
    *device = static_cast<int>(handle);
    return true;
}

bool CudaRuntime::setDevice(int device, bool throwIfInvalid) const
{
    const auto context = static_cast<CUcontext>(getPrimaryContext(device, throwIfInvalid));
    if (!context)
    {
        return false;
    }
    return checkResult(m_driver->m_setCurrentContext(context), "setDevice", throwIfInvalid);
}

Context CudaRuntime::getPrimaryContext(int device, bool throwIfInvalid) const
{
    if (!isLoaded())
    {
        _reportUnavailable("getPrimaryContext", throwIfInvalid);
        return nullptr;
    }
    CUresult status = CUDA_SUCCESS;
    CUcontext context = m_driver->getPrimaryContext(device, &status);
    // Reported through checkResult so an out-of-range ordinal still surfaces as an invalid-device
    // error with its code, rather than being flattened into "the driver was not loaded".
    checkResult(status, "getPrimaryContext", throwIfInvalid);
    return context;
}

bool CudaRuntime::pushContext(Context context, bool throwIfInvalid) const
{
    if (!isLoaded())
    {
        return _reportUnavailable("pushContext", throwIfInvalid);
    }
    return checkResult(m_driver->m_pushContext(static_cast<CUcontext>(context)), "pushContext", throwIfInvalid);
}

bool CudaRuntime::popContext(bool throwIfInvalid) const
{
    if (!isLoaded())
    {
        return _reportUnavailable("popContext", throwIfInvalid);
    }
    CUcontext previous{};
    return checkResult(m_driver->m_popContext(&previous), "popContext", throwIfInvalid);
}

bool CudaRuntime::allocate(void** devicePointer, size_t size, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.allocate");
    if (!_ensureContext("allocate", throwIfInvalid))
    {
        return false;
    }
    CUdeviceptr allocation{};
    if (!checkResult(m_driver->m_allocate(&allocation, size), "allocate", throwIfInvalid))
    {
        return false;
    }
    *devicePointer = reinterpret_cast<void*>(allocation);
    return true;
}

bool CudaRuntime::deallocate(void* devicePointer, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.deallocate");
    if (!_ensureContext("deallocate", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_deallocate(toDevicePointer(devicePointer)), "deallocate", throwIfInvalid);
}

bool CudaRuntime::copy(void* destination, const void* source, size_t size, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.copy");
    if (!_ensureContext("copy", throwIfInvalid))
    {
        return false;
    }
    return checkResult(
        m_driver->m_copy(toDevicePointer(destination), toDevicePointer(source), size), "copy", throwIfInvalid);
}

bool CudaRuntime::copyAsync(void* destination, const void* source, size_t size, Stream stream, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.copyAsync");
    if (!_ensureContext("copyAsync", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_copyAsync(
                           toDevicePointer(destination), toDevicePointer(source), size, static_cast<CUstream>(stream)),
                       "copyAsync", throwIfInvalid);
}

bool CudaRuntime::fill(void* devicePointer, int value, size_t size, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.fill");
    if (!_ensureContext("fill", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_fill(toDevicePointer(devicePointer), static_cast<unsigned char>(value), size),
                       "fill", throwIfInvalid);
}

bool CudaRuntime::createEvent(Event* event, unsigned int flags, bool throwIfInvalid) const
{
    if (!_ensureContext("createEvent", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_createEvent(reinterpret_cast<CUevent*>(event), flags), "createEvent", throwIfInvalid);
}

bool CudaRuntime::destroyEvent(Event event, bool throwIfInvalid) const
{
    if (!_ensureContext("destroyEvent", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_destroyEvent(static_cast<CUevent>(event)), "destroyEvent", throwIfInvalid);
}

bool CudaRuntime::recordEvent(Event event, Stream stream, bool throwIfInvalid) const
{
    if (!_ensureContext("recordEvent", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_recordEvent(static_cast<CUevent>(event), static_cast<CUstream>(stream)),
                       "recordEvent", throwIfInvalid);
}

EventStatus CudaRuntime::queryEvent(Event event) const
{
    if (!_ensureContext("queryEvent", /*throwIfInvalid=*/false))
    {
        return EventStatus::eFailed;
    }
    switch (m_driver->m_queryEvent(static_cast<CUevent>(event)))
    {
    case CUDA_SUCCESS:
        return EventStatus::eComplete;
    case CUDA_ERROR_NOT_READY:
        return EventStatus::eNotReady;
    default:
        return EventStatus::eFailed;
    }
}

bool CudaRuntime::synchronizeEvent(Event event, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.synchronizeEvent");
    if (!_ensureContext("synchronizeEvent", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_synchronizeEvent(static_cast<CUevent>(event)), "synchronizeEvent", throwIfInvalid);
}

bool CudaRuntime::waitEvent(Stream stream, Event event, unsigned int flags, bool throwIfInvalid) const
{
    if (!_ensureContext("waitEvent", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_waitEvent(static_cast<CUstream>(stream), static_cast<CUevent>(event), flags),
                       "waitEvent", throwIfInvalid);
}

bool CudaRuntime::createStream(Stream* stream, unsigned int flags, bool throwIfInvalid) const
{
    if (!_ensureContext("createStream", throwIfInvalid))
    {
        return false;
    }
    return checkResult(
        m_driver->m_createStream(reinterpret_cast<CUstream*>(stream), flags), "createStream", throwIfInvalid);
}

bool CudaRuntime::destroyStream(Stream stream, bool throwIfInvalid) const
{
    if (!_ensureContext("destroyStream", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_destroyStream(static_cast<CUstream>(stream)), "destroyStream", throwIfInvalid);
}

bool CudaRuntime::synchronizeStream(Stream stream, bool throwIfInvalid) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.cuda");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CudaRuntime.synchronizeStream");
    if (!_ensureContext("synchronizeStream", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_synchronizeStream(static_cast<CUstream>(stream)), "synchronizeStream", throwIfInvalid);
}

bool CudaRuntime::getStreamDevice(Stream stream, int* device, bool throwIfInvalid) const
{
    if (!_ensureContext("getStreamDevice", throwIfInvalid))
    {
        return false;
    }
    CUdevice handle{};
    if (m_driver->m_getStreamDevice)
    {
        if (!checkResult(
                m_driver->m_getStreamDevice(static_cast<CUstream>(stream), &handle), "getStreamDevice", throwIfInvalid))
        {
            return false;
        }
        *device = static_cast<int>(handle);
        return true;
    }

    // Drivers before CUDA 12.8: read the device of the stream's context, binding it only for the query.
    CUcontext context{};
    if (!checkResult(
            m_driver->m_getStreamContext(static_cast<CUstream>(stream), &context), "getStreamDevice", throwIfInvalid) ||
        !checkResult(m_driver->m_pushContext(context), "getStreamDevice", throwIfInvalid))
    {
        return false;
    }
    const CUresult status = m_driver->m_getContextDevice(&handle);
    CUcontext previous{};
    m_driver->m_popContext(&previous);
    if (!checkResult(status, "getStreamDevice", throwIfInvalid))
    {
        return false;
    }
    *device = static_cast<int>(handle);
    return true;
}

bool CudaRuntime::launchHostFunction(Stream stream, HostFunction function, void* userData, bool throwIfInvalid) const
{
    if (!_ensureContext("launchHostFunction", throwIfInvalid))
    {
        return false;
    }
    return checkResult(m_driver->m_launchHostFunction(static_cast<CUstream>(stream), function, userData),
                       "launchHostFunction", throwIfInvalid);
}

bool CudaRuntime::getPointerAttributes(PointerAttributes* attributes, const void* pointer, bool throwIfInvalid) const
{
    *attributes = PointerAttributes{};
    if (!_ensureContext("getPointerAttributes", throwIfInvalid))
    {
        return false;
    }

    unsigned int memoryType = 0;
    const CUresult result =
        m_driver->m_getPointerAttribute(&memoryType, CU_POINTER_ATTRIBUTE_MEMORY_TYPE, toDevicePointer(pointer));
    if (result != CUDA_SUCCESS)
    {
        return checkResult(result, "getPointerAttributes", throwIfInvalid);
    }
    attributes->isDevice = memoryType == CU_MEMORYTYPE_DEVICE || memoryType == CU_MEMORYTYPE_UNIFIED;

    int ordinal = -1;
    if (m_driver->m_getPointerAttribute(&ordinal, CU_POINTER_ATTRIBUTE_DEVICE_ORDINAL, toDevicePointer(pointer)) !=
        CUDA_SUCCESS)
    {
        ordinal = -1;
    }
    attributes->device = ordinal;
    return true;
}

} // namespace cuda
} // namespace common
} // namespace isaacsim
