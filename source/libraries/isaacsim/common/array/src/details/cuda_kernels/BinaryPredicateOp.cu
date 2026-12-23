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

#include "StridedElementWise.hpp"
#include "details/CudaKernel.hpp"
#include "details/KernelExport.hpp"

#include <isaacsim/common/array/Dtype.hpp>

#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>

using isaacsim::common::array::Dtype;
using isaacsim::common::array::details::BinaryPredicateOp;
using isaacsim::common::array::details::elementWiseOffsets;
using isaacsim::common::array::details::InlineElementWiseLayout;
using isaacsim::common::array::details::launchStridedElementWise;

namespace
{

// Every comparison against NaN is false except `!=`, as in IEEE 754 and NumPy. The logical operations
// reach the kernel with boolean operands, but the cast keeps them valid for every instantiation.
template <typename T>
__device__ bool applyPredicate(T source1, T source2, BinaryPredicateOp operation)
{
    switch (operation)
    {
    case BinaryPredicateOp::eLess:
        return source1 < source2;
    case BinaryPredicateOp::eLessEqual:
        return source1 <= source2;
    case BinaryPredicateOp::eGreater:
        return source1 > source2;
    case BinaryPredicateOp::eGreaterEqual:
        return source1 >= source2;
    case BinaryPredicateOp::eEqual:
        return source1 == source2;
    case BinaryPredicateOp::eNotEqual:
        return source1 != source2;
    case BinaryPredicateOp::eLogicalAnd:
        return static_cast<bool>(source1) && static_cast<bool>(source2);
    case BinaryPredicateOp::eLogicalOr:
        return static_cast<bool>(source1) || static_cast<bool>(source2);
    case BinaryPredicateOp::eLogicalXor:
        return static_cast<bool>(source1) != static_cast<bool>(source2);
    }
    return false;
}

// Applies the test at every position of the shape, reading both operands and writing the destination
// through their strides; see elementWiseOffsets().
template <typename T>
__global__ void binaryPredicateOpKernel(const T* source1,
                                        const T* source2,
                                        bool* destination,
                                        InlineElementWiseLayout inlineLayout,
                                        const int64_t* deviceLayout,
                                        size_t ndim,
                                        size_t count,
                                        BinaryPredicateOp operation)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i < count)
    {
        const auto offsets = elementWiseOffsets(i, inlineLayout, deviceLayout, ndim);
        destination[offsets.destination] = applyPredicate<T>(source1[offsets.first], source2[offsets.second], operation);
    }
}

} // namespace


// `layout` is a host array holding the strides of both operands and of the destination, then the shape, `ndim`
// values each. The launch is ordered on `stream` and does not block the calling thread, except on a device
// without memory pools when the layout is too long to pass by value.
ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT cudaError_t binaryPredicateOpStridedFunction(const void* source1,
                                                                                 const void* source2,
                                                                                 void* destination,
                                                                                 const int64_t* layout,
                                                                                 size_t ndim,
                                                                                 size_t count,
                                                                                 int32_t kind,
                                                                                 int32_t operation,
                                                                                 cudaStream_t stream)
{
    return Dtype::dispatchByKind(
        static_cast<Dtype::Kind>(kind),
        [&](auto sample) -> cudaError_t
        {
            using T = decltype(sample);
            return launchStridedElementWise(
                layout, ndim, count, stream,
                [&](int blocks, int threads, const InlineElementWiseLayout& inlineLayout, const int64_t* deviceLayout)
                {
                    binaryPredicateOpKernel<T><<<blocks, threads, 0, stream>>>(
                        static_cast<const T*>(source1), static_cast<const T*>(source2), static_cast<bool*>(destination),
                        inlineLayout, deviceLayout, ndim, count, static_cast<BinaryPredicateOp>(operation));
                });
        });
}
