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

#include "details/CudaKernel.hpp"
#include "details/KernelExport.hpp"

#include <isaacsim/common/array/Dtype.hpp>

#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>
#include <type_traits>

using isaacsim::common::array::Dtype;
using isaacsim::common::array::details::UnaryPredicateOp;

namespace
{

// Boolean and integer values are always finite, never NaN, and never infinite, as in NumPy.
template <typename T>
__device__ bool applyPredicate(T source, UnaryPredicateOp operation)
{
    switch (operation)
    {
    case UnaryPredicateOp::eLogicalNot:
        return !static_cast<bool>(source);
    case UnaryPredicateOp::eIsFinite:
        if constexpr (std::is_floating_point_v<T>)
        {
            return ::isfinite(source);
        }
        return true;
    case UnaryPredicateOp::eIsNan:
        if constexpr (std::is_floating_point_v<T>)
        {
            return ::isnan(source);
        }
        return false;
    case UnaryPredicateOp::eIsInfinite:
        if constexpr (std::is_floating_point_v<T>)
        {
            return ::isinf(source);
        }
        return false;
    }
    return false;
}

template <typename T>
__global__ void unaryPredicateOpKernel(const T* source, bool* destination, size_t count, UnaryPredicateOp operation)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i < count)
    {
        destination[i] = applyPredicate<T>(source[i], operation);
    }
}

template <typename T>
cudaError_t launchKernel(const void* source, void* destination, size_t count, UnaryPredicateOp operation, cudaStream_t stream)
{
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    unaryPredicateOpKernel<T><<<blocks, threadsPerBlock, 0, stream>>>(
        static_cast<const T*>(source), static_cast<bool*>(destination), count, operation);
    return cudaGetLastError();
}

} // namespace


ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT cudaError_t unaryPredicateOpFunction(
    const void* source, void* destination, size_t count, int32_t kind, int32_t operation, cudaStream_t stream)
{
    return Dtype::dispatchByKind(static_cast<Dtype::Kind>(kind),
                                 [&](auto sample) -> cudaError_t
                                 {
                                     using T = decltype(sample);
                                     return launchKernel<T>(
                                         source, destination, count, static_cast<UnaryPredicateOp>(operation), stream);
                                 });
}
