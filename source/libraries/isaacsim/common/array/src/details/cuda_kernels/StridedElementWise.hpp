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
// Shared by the element-wise kernels of the standalone `isaacsim-common-array-cuda-kernels` shared
// library. Compiled by nvcc only.

#pragma once

#include "ScratchBuffer.hpp"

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
 * @brief Number of layout values passed to an element-wise kernel by value.
 * @details The layout holds four values per axis, so up to 22 axes travel without an upload; 88 values
 *          are 704 bytes, well inside the kernel parameter limit.
 */
constexpr size_t g_kMaxInlineElementWiseValues = 88;

/** @brief Layout of an element-wise kernel passed by value. */
using InlineElementWiseLayout = InlineValues<g_kMaxInlineElementWiseValues>;

/** @brief Element offsets of one logical position in the two operands and the destination. */
struct ElementWiseOffsets
{
    /** @brief Offset into the first operand, in elements. */
    int64_t first;

    /** @brief Offset into the second operand, in elements. */
    int64_t second;

    /** @brief Offset into the destination, in elements. */
    int64_t destination;
};

/**
 * @brief Returns the element offsets of the logical position @p linear, in row-major order.
 * @details The layout holds the strides of the first operand, of the second operand, and of the
 *          destination, then the shape, @p ndim values each. It is read from @p inlineLayout, or from
 *          @p deviceLayout when that is not null. A stride of 0 replicates an axis of an operand. Only the
 *          axes inside the outermost one cost a division, so a 1-D layout, which a dense operation's axes
 *          merge into, costs none.
 * @param[in] linear Row-major position in the shape.
 * @param[in] inlineLayout Layout passed by value.
 * @param[in] deviceLayout Device-resident layout, or `nullptr` to read @p inlineLayout.
 * @param[in] ndim Number of axes.
 * @return The three offsets.
 */
__device__ inline ElementWiseOffsets elementWiseOffsets(size_t linear,
                                                        const InlineElementWiseLayout& inlineLayout,
                                                        const int64_t* deviceLayout,
                                                        size_t ndim)
{
    auto layout = [&](size_t offset) { return deviceLayout ? deviceLayout[offset] : inlineLayout.values[offset]; };
    ElementWiseOffsets offsets{ 0, 0, 0 };
    if (ndim == 0)
    {
        return offsets;
    }
    size_t remaining = linear;
    for (size_t axis = ndim - 1; axis > 0; --axis)
    {
        const auto size = static_cast<size_t>(layout(3 * ndim + axis));
        const auto index = static_cast<int64_t>(remaining % size);
        remaining /= size;
        offsets.first += index * layout(axis);
        offsets.second += index * layout(ndim + axis);
        offsets.destination += index * layout(2 * ndim + axis);
    }
    // The outermost axis takes what remains of the position, which is in range because `linear` is.
    const auto index = static_cast<int64_t>(remaining);
    offsets.first += index * layout(0);
    offsets.second += index * layout(ndim);
    offsets.destination += index * layout(2 * ndim);
    return offsets;
}

/**
 * @brief Launches a strided element-wise kernel over @p count positions.
 * @details Passes the layout by value when it fits, and otherwise uploads it for the duration of the
 *          launch. Nothing is allocated on the host, so the call is safe from an `extern "C"` entry point.
 * @tparam Launch Callable as `void(int blocks, int threads, const InlineElementWiseLayout&, const int64_t*)`
 *         that launches the kernel.
 * @param[in] layout Host layout of `4 * ndim` values, as read by @ref elementWiseOffsets().
 * @param[in] ndim Number of axes.
 * @param[in] count Number of positions.
 * @param[in] stream Stream the launch is ordered on.
 * @param[in] launch Launches the kernel.
 * @return `cudaSuccess`, or the first CUDA error, already cleared from the runtime's last-error slot.
 */
template <typename Launch>
cudaError_t launchStridedElementWise(const int64_t* layout, size_t ndim, size_t count, cudaStream_t stream, Launch&& launch)
{
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    return consumeError(launchWithValues<g_kMaxInlineElementWiseValues>(
        layout, 4 * ndim, stream,
        [&](const InlineElementWiseLayout& inlineLayout, const int64_t* deviceLayout)
        {
            launch(blocks, threadsPerBlock, inlineLayout, deviceLayout);
            return cudaGetLastError();
        }));
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
