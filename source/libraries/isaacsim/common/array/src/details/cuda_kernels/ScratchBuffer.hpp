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
// Shared by the kernels of the standalone `isaacsim-common-array-cuda-kernels` shared library.

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{

/**
 * @brief Device memory holding kernel arguments that are too long to pass by value.
 */
struct ScratchBuffer
{
    /**
     * @brief Device pointer to the uploaded bytes, or `nullptr` when nothing is held.
     */
    void* data = nullptr;

    /**
     * @brief Whether @ref data came from the library's stream-ordered memory pool.
     */
    bool pooled = false;
};

/**
 * @brief Allocates device memory ordered on a stream and uploads host bytes into it.
 * @details
 * The memory belongs to the device of @p stream. It comes from the library's memory pool for that device
 * when the device supports memory pools, so neither the allocation nor the copy waits for earlier work
 * on the device. The pool keeps a few megabytes between uses instead of returning them to the system at
 * every synchronization. Without memory pools, or when the `ISAACSIM_COMMON_ARRAY_CUDA_MEMORY_POOL`
 * environment variable is `0`, the memory comes from `cudaMalloc`, which requires @p stream to belong to
 * the current device and otherwise fails with `cudaErrorInvalidDevice`.
 *
 * @p host must be pageable memory, such as a `std::vector`'s storage: the copy then stages it before
 * returning, so it may be freed as soon as this returns. Pinned host memory would still be read after
 * this returns.
 * @param[in] host Pageable host bytes to upload.
 * @param[in] byteCount Number of bytes to upload.
 * @param[in] stream Stream that orders the allocation, the copy, and the work that reads the buffer.
 * @param[out] buffer Receives the device memory. Left empty on failure.
 * @return `cudaSuccess`, or the first CUDA error.
 */
cudaError_t uploadScratch(const void* host, size_t byteCount, cudaStream_t stream, ScratchBuffer& buffer);

/**
 * @brief Releases a scratch buffer once the work queued on a stream before this call has finished.
 * @details
 * A pooled buffer is freed on @p stream without blocking. Any other buffer blocks the calling thread
 * until @p stream has finished, then is freed; the synchronization status is returned, because a fault
 * during execution surfaces there.
 * @param[in,out] buffer Buffer to release. Empty afterwards.
 * @param[in] stream Stream the buffer was uploaded on.
 * @return `cudaSuccess`, or the first CUDA error.
 */
cudaError_t releaseScratch(ScratchBuffer& buffer, cudaStream_t stream);

/**
 * @brief Clears an error that is being returned to the caller from the runtime's last-error slot.
 * @details Without this, the next launch in this library would report the same error again.
 * @param[in] result Result about to be returned.
 * @return @p result.
 */
cudaError_t consumeError(cudaError_t result);

/**
 * @brief A fixed number of `int64_t` values passed to a kernel by value.
 * @tparam Capacity Maximum number of values. Kernel parameters are limited to 4 KB in total.
 */
template <size_t Capacity>
struct InlineValues
{
    static_assert(Capacity > 0, "InlineValues needs room for at least one value");
    // The whole kernel parameter list is limited to 4 KB; this leaves 1 KB for the other arguments.
    static_assert(Capacity * sizeof(int64_t) <= 3072, "InlineValues would not fit in the kernel parameters");

    /**
     * @brief The values. Only as many as were passed to @ref launchWithValues() are meaningful.
     */
    int64_t values[Capacity];
};

/**
 * @brief Launches a kernel that reads host values, passing them by value when they fit.
 * @details
 * Up to @p Capacity values are copied into an @ref InlineValues and passed with a null device pointer,
 * so the launch needs no allocation, upload, or synchronization. More values are uploaded with
 * @ref uploadScratch(), passed as a device pointer with an empty @ref InlineValues, and released with
 * @ref releaseScratch() after the launch. An error left in the runtime's last-error slot by an earlier,
 * already-reported call is cleared first, so @p launch can report its own launch with
 * `cudaGetLastError()`. A returned error is left in that slot; pass it through @ref consumeError() before
 * returning it from an entry point.
 * @tparam Capacity Number of values that can be passed by value.
 * @tparam Launch Callable as `cudaError_t(const InlineValues<Capacity>&, const int64_t*)`.
 * @param[in] values Pageable host values.
 * @param[in] count Number of values.
 * @param[in] stream Stream the launch is ordered on.
 * @param[in] launch Launches the kernel and returns its launch status.
 * @return `cudaSuccess`, or the first CUDA error.
 */
template <size_t Capacity, typename Launch>
cudaError_t launchWithValues(const int64_t* values, size_t count, cudaStream_t stream, Launch&& launch)
{
    static_cast<void>(cudaGetLastError());
    if (count <= Capacity)
    {
        InlineValues<Capacity> inlineValues{};
        std::copy_n(values, count, inlineValues.values);
        return launch(inlineValues, nullptr);
    }
    ScratchBuffer scratch;
    cudaError_t result = uploadScratch(values, count * sizeof(int64_t), stream, scratch);
    if (result != cudaSuccess)
    {
        return result;
    }
    result = launch(InlineValues<Capacity>{}, static_cast<const int64_t*>(scratch.data));
    const cudaError_t releaseResult = releaseScratch(scratch, stream);
    return result == cudaSuccess ? releaseResult : result;
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
