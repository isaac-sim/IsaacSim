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
//
// Compiled by nvcc into the standalone `isaacsim-common-array-cuda-kernels` shared library.
// Never linked into `isaacsim-common-array` itself -- see CudaKernel.hpp.

#include "ScratchBuffer.hpp"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{
namespace
{

// Devices with an ordinal at or above this use cudaMalloc instead of a memory pool.
constexpr int g_kMaxPoolDevices = 64;

// Memory a pool keeps between uses. Without it, the pool returns everything to the system at each
// synchronization, so large uploads separated by host reads would map new physical memory every time.
// Uploads are layouts and index lists, a few kilobytes even for long ones, so a few megabytes suffice.
constexpr uint64_t g_kPoolReleaseThreshold = uint64_t{ 4 } << 20;

// Setting this environment variable to "0" disables the pools, so the cudaMalloc fallback that devices
// without memory pools use can be exercised on any device.
constexpr const char* g_kPoolEnvironmentVariable = "ISAACSIM_COMMON_ARRAY_CUDA_MEMORY_POOL";

// The library's own pools, rather than each device's default pool, so that the release threshold does
// not change memory behavior for other users of the default pool in the process. The pools live for the
// rest of the process; a cudaDeviceReset() by another component would invalidate them, which, like the
// cached operation streams, is accepted.
struct PoolRegistry
{
    std::mutex mutex;
    std::array<bool, g_kMaxPoolDevices> checked{};
    std::array<cudaMemPool_t, g_kMaxPoolDevices> pools{};
};

bool arePoolsDisabled()
{
    const char* value = std::getenv(g_kPoolEnvironmentVariable);
    return value != nullptr && std::strcmp(value, "0") == 0;
}

PoolRegistry& getPoolRegistry()
{
    static PoolRegistry registry;
    return registry;
}

cudaError_t createPool(int device, cudaMemPool_t& pool)
{
    cudaMemPoolProps properties{};
    properties.allocType = cudaMemAllocationTypePinned;
    properties.handleTypes = cudaMemHandleTypeNone;
    properties.location.type = cudaMemLocationTypeDevice;
    properties.location.id = device;
    cudaError_t result = cudaMemPoolCreate(&pool, &properties);
    if (result != cudaSuccess)
    {
        return result;
    }
    uint64_t threshold = g_kPoolReleaseThreshold;
    result = cudaMemPoolSetAttribute(pool, cudaMemPoolAttrReleaseThreshold, &threshold);
    if (result != cudaSuccess)
    {
        static_cast<void>(cudaMemPoolDestroy(pool));
        pool = nullptr;
    }
    return result;
}

// Returns the library's memory pool for `device`, or nullptr when the device has no memory pools, the
// pool could not be created, or pools are disabled; callers then use cudaMalloc. The pool is created on
// first use, and a failure to create it is not retried.
cudaMemPool_t getPool(int device)
{
    if (device < 0 || device >= g_kMaxPoolDevices || arePoolsDisabled())
    {
        return nullptr;
    }
    cudaMemPool_t pool = nullptr;
    try
    {
        PoolRegistry& registry = getPoolRegistry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto slot = static_cast<size_t>(device);
        if (!registry.checked[slot])
        {
            registry.checked[slot] = true;
            int supported = 0;
            if (cudaDeviceGetAttribute(&supported, cudaDevAttrMemoryPoolsSupported, device) == cudaSuccess &&
                supported != 0 && createPool(device, registry.pools[slot]) != cudaSuccess)
            {
                registry.pools[slot] = nullptr;
            }
            // A failed query or creation must not be reported by a later, unrelated launch.
            static_cast<void>(cudaGetLastError());
        }
        pool = registry.pools[slot];
    }
    catch (...)
    {
        // std::mutex can throw, and an exception must not leave this extern "C" library; fall back to
        // cudaMalloc instead.
        return nullptr;
    }
    return pool;
}

// Returns the device of `stream`. cudaStreamGetDevice() needs a CUDA 12.8 driver; with an older one, the
// current device is used, which is the stream's device for every caller in this library.
cudaError_t getStreamDevice(cudaStream_t stream, int& device)
{
    if (cudaStreamGetDevice(stream, &device) == cudaSuccess)
    {
        return cudaSuccess;
    }
    static_cast<void>(cudaGetLastError());
    return cudaGetDevice(&device);
}

// Allocates `byteCount` bytes on `device` with cudaMalloc, which allocates on the current device. Switching
// the current device here could not restore a non-primary context afterwards, so a stream on another
// device is rejected instead.
cudaError_t allocateOnDevice(void** data, size_t byteCount, int device)
{
    int currentDevice = 0;
    const cudaError_t result = cudaGetDevice(&currentDevice);
    if (result != cudaSuccess)
    {
        return result;
    }
    return currentDevice == device ? cudaMalloc(data, byteCount) : cudaErrorInvalidDevice;
}

} // namespace

cudaError_t uploadScratch(const void* host, size_t byteCount, cudaStream_t stream, ScratchBuffer& buffer)
{
    buffer = ScratchBuffer{};
    int device = 0;
    cudaError_t result = getStreamDevice(stream, device);
    if (result != cudaSuccess)
    {
        return result;
    }
    const cudaMemPool_t pool = getPool(device);
    void* data = nullptr;
    result = pool != nullptr ? cudaMallocFromPoolAsync(&data, byteCount, pool, stream) :
                               allocateOnDevice(&data, byteCount, device);
    if (result != cudaSuccess)
    {
        return result;
    }
    ScratchBuffer allocated{ data, pool != nullptr };
    // From pageable host memory, the copy returns once the bytes are staged, so the caller may free them.
    // Pinned host memory would be read asynchronously; see the header.
    result = cudaMemcpyAsync(data, host, byteCount, cudaMemcpyHostToDevice, stream);
    if (result != cudaSuccess)
    {
        static_cast<void>(releaseScratch(allocated, stream));
        return result;
    }
    buffer = allocated;
    return cudaSuccess;
}

cudaError_t releaseScratch(ScratchBuffer& buffer, cudaStream_t stream)
{
    if (buffer.data == nullptr)
    {
        return cudaSuccess;
    }
    cudaError_t result = cudaSuccess;
    if (buffer.pooled)
    {
        result = cudaFreeAsync(buffer.data, stream);
    }
    else
    {
        result = cudaStreamSynchronize(stream);
        const cudaError_t freeResult = cudaFree(buffer.data);
        result = result == cudaSuccess ? freeResult : result;
    }
    buffer = ScratchBuffer{};
    return result;
}

cudaError_t consumeError(cudaError_t result)
{
    if (result != cudaSuccess)
    {
        static_cast<void>(cudaGetLastError());
    }
    return result;
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
