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
#include "details/KernelExport.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>

namespace
{

using isaacsim::common::array::details::consumeError;
using isaacsim::common::array::details::InlineValues;
using isaacsim::common::array::details::launchWithValues;

template <typename T>
__device__ bool copyAlignedElement(const unsigned char* source, unsigned char* destination)
{
    if (reinterpret_cast<uintptr_t>(source) % sizeof(T) != 0 || reinterpret_cast<uintptr_t>(destination) % sizeof(T) != 0)
    {
        return false;
    }
    *reinterpret_cast<T*>(destination) = *reinterpret_cast<const T*>(source);
    return true;
}

// Copies one element with a single store when it is aligned, so that threads writing the same
// repeated position each land a whole element rather than interleaving bytes.
__device__ void copyElement(const unsigned char* source, unsigned char* destination, size_t elementSize)
{
    bool copied = false;
    switch (elementSize)
    {
    case 1:
        copied = copyAlignedElement<uint8_t>(source, destination);
        break;
    case 2:
        copied = copyAlignedElement<uint16_t>(source, destination);
        break;
    case 4:
        copied = copyAlignedElement<uint32_t>(source, destination);
        break;
    case 8:
        copied = copyAlignedElement<uint64_t>(source, destination);
        break;
    default:
        break;
    }
    for (size_t byte = 0; !copied && byte < elementSize; ++byte)
    {
        destination[byte] = source[byte];
    }
}

// Layouts of up to this many values -- three per axis plus one per position -- travel as a by-value
// kernel argument, so a small copy needs no allocation, upload, or synchronization. 88 values are
// 704 bytes, comfortably inside the 4 KB kernel parameter limit: a strided copy of up to 29 axes, or
// a 3-D scatter with up to 79 positions.
constexpr size_t g_kMaxInlineLayoutValues = 88;

constexpr int g_kThreadsPerBlock = 256;

using InlineLayout = InlineValues<g_kMaxInlineLayoutValues>;

// Element-wise copy between two strided layouts sharing one logical shape: every logical element is
// read at the dot product of its multi-index with the source strides and written at the dot product
// with the destination strides. A source stride of 0 replicates that source axis.
//
// When `axis` is below `ndim`, the copy scatters along it: the destination position along `axis` is
// looked up in the positions instead of being the logical position itself, so
// `destination[..., positions[j], ...] = source[..., j, ...]`, and `shape[axis]` is the number of
// positions. With `axis == ndim`, nothing is looked up.
//
// The layout holds the source strides, destination strides, and shape (`ndim` values each), then the
// positions, and is read from `inlineLayout` or, when it is too long to pass by value, from the
// device-resident `deviceLayout`.
__global__ void stridedCopyKernel(const unsigned char* source,
                                  unsigned char* destination,
                                  InlineLayout inlineLayout,
                                  const int64_t* deviceLayout,
                                  size_t ndim,
                                  size_t axis,
                                  size_t elementSize,
                                  size_t totalElements)
{
    const size_t linear = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (linear >= totalElements)
    {
        return;
    }
    auto layout = [&](size_t offset) { return deviceLayout ? deviceLayout[offset] : inlineLayout.values[offset]; };
    size_t remaining = linear;
    int64_t sourceOffset = 0;
    int64_t destinationOffset = 0;
    for (size_t current = ndim; current-- > 0;)
    {
        const auto size = static_cast<size_t>(layout(2 * ndim + current));
        const auto index = static_cast<int64_t>(remaining % size);
        remaining /= size;
        sourceOffset += index * layout(current);
        const int64_t destinationIndex = current == axis ? layout(3 * ndim + static_cast<size_t>(index)) : index;
        destinationOffset += destinationIndex * layout(ndim + current);
    }
    const unsigned char* sourceElement = source + static_cast<size_t>(sourceOffset) * elementSize;
    unsigned char* destinationElement = destination + static_cast<size_t>(destinationOffset) * elementSize;
    copyElement(sourceElement, destinationElement, elementSize);
}

// Copies with a layout of `layoutCount` host values, passed by value when they fit.
cudaError_t stridedCopy(const void* source,
                        void* destination,
                        const int64_t* layout,
                        size_t layoutCount,
                        size_t ndim,
                        size_t axis,
                        size_t elementSize,
                        size_t totalElements,
                        cudaStream_t stream)
{
    const int blocks = static_cast<int>((totalElements + g_kThreadsPerBlock - 1) / g_kThreadsPerBlock);
    return launchWithValues<g_kMaxInlineLayoutValues>(
        layout, layoutCount, stream,
        [&](const InlineLayout& inlineLayout, const int64_t* deviceLayout)
        {
            stridedCopyKernel<<<blocks, g_kThreadsPerBlock, 0, stream>>>(
                static_cast<const unsigned char*>(source), static_cast<unsigned char*>(destination), inlineLayout,
                deviceLayout, ndim, axis, elementSize, totalElements);
            return cudaGetLastError();
        });
}

} // namespace

// `layout` is a host array holding the source strides, destination strides, and shape, `ndim` values
// each. The copy is ordered on `stream` and does not block the calling thread, except on a device
// without memory pools when the layout is too long to pass by value. Nothing is allocated on the host:
// this is an `extern "C"` entry point, so an escaping exception would cross a module boundary.
ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT cudaError_t copyStridedFunction(const void* source,
                                                                    void* destination,
                                                                    const int64_t* layout,
                                                                    size_t ndim,
                                                                    size_t elementSize,
                                                                    size_t totalElements,
                                                                    cudaStream_t stream)
{
    if (totalElements == 0)
    {
        return cudaSuccess;
    }
    if (ndim == 0)
    {
        // 0-D: the single element always sits at offset 0 on both sides.
        return consumeError(cudaMemcpyAsync(destination, source, elementSize, cudaMemcpyDeviceToDevice, stream));
    }
    return consumeError(
        stridedCopy(source, destination, layout, 3 * ndim, ndim, ndim, elementSize, totalElements, stream));
}

// `layout` is a host array holding the source strides, destination strides, and shape (`ndim` values
// each), then `positionCount` positions. Ordered like copyStridedFunction().
ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT cudaError_t scatterStridedFunction(const void* source,
                                                                       void* destination,
                                                                       const int64_t* layout,
                                                                       size_t ndim,
                                                                       size_t positionCount,
                                                                       size_t axis,
                                                                       size_t elementSize,
                                                                       size_t totalElements,
                                                                       cudaStream_t stream)
{
    if (totalElements == 0)
    {
        return cudaSuccess;
    }
    return consumeError(stridedCopy(
        source, destination, layout, 3 * ndim + positionCount, ndim, axis, elementSize, totalElements, stream));
}
