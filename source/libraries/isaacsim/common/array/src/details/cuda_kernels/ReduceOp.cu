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

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>
#include <type_traits>

using isaacsim::common::array::Dtype;
using isaacsim::common::array::details::ReduceOp;

namespace
{

constexpr int g_kThreadsPerBlock = 256;
// Rows at most this long are reduced by one thread each; longer rows get a block each.
constexpr size_t g_kRowLengthPerThread = 32;
// Grid-stride loops cover any number of rows, so the grid never needs to exceed this many blocks.
constexpr size_t g_kMaxBlocks = 65535;

// Every kernel below reduces `rows` contiguous rows of `rowLength` elements each into one element
// per row, so the host lays out the operand with the reduced axes last. A row is reduced either by
// one thread, folding it sequentially, or by one block, whose threads each fold a share before the
// per-thread results are combined through shared memory. Neither path needs cross-block atomics or
// scratch memory. Each operation is an `Op` type that seeds, loads, combines, and stores; the
// sibling pairs (all/any, min/max, sum/prod) share one type templated on a compile-time bool that
// picks the operation within the pair, so the per-element loop carries no runtime branch.

// Shared block-wide tree reduction: fold `value` into `shared`, synchronize, then halve the active
// range until a single combined result remains in `shared[0]`.
template <typename Op>
__device__ __forceinline__ typename Op::Acc blockReduce(typename Op::Acc value, typename Op::Acc* shared)
{
    const int threadId = static_cast<int>(threadIdx.x);
    shared[threadId] = value;
    __syncthreads();

    for (int stride = g_kThreadsPerBlock / 2; stride > 0; stride >>= 1)
    {
        if (threadId < stride)
        {
            shared[threadId] = Op::combine(shared[threadId], shared[threadId + stride]);
        }
        __syncthreads();
    }
    return shared[0];
}

// eAll and eAny: the result is a boolean for every operand kind. Folds as int rather than bool:
// shared arrays of bool are not guaranteed to be free of bank-conflict padding surprises, and the
// tree reduction only needs a 0/1 flag.
template <typename T, bool IsAll>
struct AllAnyOp
{
    using In = T;
    using Acc = int;
    using Out = bool;

    static __device__ __forceinline__ Acc identity(const In*)
    {
        return IsAll ? 1 : 0;
    }
    static __device__ __forceinline__ Acc load(In value)
    {
        return static_cast<bool>(value) ? 1 : 0;
    }
    static __device__ __forceinline__ Acc combine(Acc a, Acc b)
    {
        if constexpr (IsAll)
        {
            return a && b;
        }
        else
        {
            return a || b;
        }
    }
    static __device__ __forceinline__ Out store(Acc value)
    {
        return value != 0;
    }
};

// eMin and eMax: the result is an element of T, seeded from the row's first element since the
// extremum reductions have no representable identity. The host rejects an empty row, so the first
// element always exists, and folding in an element the row already contains cannot change the
// result. This is the only pair booleans reach: sum and product promote a boolean operand to an
// integer accumulator on the host side, as in NumPy, so `T` is never `bool` for SumProdOp.
template <typename T, bool IsMin>
struct MinMaxOp
{
    using In = T;
    using Acc = T;
    using Out = T;

    static __device__ __forceinline__ Acc identity(const In* row)
    {
        return row[0];
    }
    static __device__ __forceinline__ Acc load(In value)
    {
        return value;
    }
    static __device__ __forceinline__ Acc combine(Acc a, Acc b)
    {
        // NumPy propagates NaN through the extremum reductions. Every comparison against NaN is
        // false, so it would otherwise be silently skipped, and it has to be tested for explicitly.
        if constexpr (std::is_floating_point_v<T>)
        {
            if (a != a)
            {
                return a;
            }
            if (b != b)
            {
                return b;
            }
        }
        if constexpr (IsMin)
        {
            return b < a ? b : a;
        }
        else
        {
            return a < b ? b : a;
        }
    }
    static __device__ __forceinline__ Out store(Acc value)
    {
        return value;
    }
};

// eSum and eProd: the result is an element of T, which the host has already promoted to the
// accumulator kind.
template <typename T, bool IsSum>
struct SumProdOp
{
    using In = T;
    using Acc = T;
    using Out = T;

    static __device__ __forceinline__ Acc identity(const In*)
    {
        if constexpr (IsSum)
        {
            return T{};
        }
        else
        {
            return static_cast<T>(1);
        }
    }
    static __device__ __forceinline__ Acc load(In value)
    {
        return value;
    }
    static __device__ __forceinline__ Acc combine(Acc a, Acc b)
    {
        if constexpr (IsSum)
        {
            return static_cast<T>(a + b);
        }
        else
        {
            return static_cast<T>(a * b);
        }
    }
    static __device__ __forceinline__ Out store(Acc value)
    {
        return value;
    }
};

// One thread per row: suits short rows, where a block per row would leave most threads idle.
template <typename Op>
__global__ void reduceRowsPerThreadKernel(const typename Op::In* source,
                                          typename Op::Out* destination,
                                          size_t rows,
                                          size_t rowLength)
{
    const size_t step = static_cast<size_t>(blockDim.x) * gridDim.x;
    for (size_t row = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x; row < rows; row += step)
    {
        const typename Op::In* rowSource = source + row * rowLength;
        typename Op::Acc result = Op::identity(rowSource);
        for (size_t i = 0; i < rowLength; ++i)
        {
            result = Op::combine(result, Op::load(rowSource[i]));
        }
        destination[row] = Op::store(result);
    }
}

// One block per row: suits long rows, which the block's threads split before combining.
template <typename Op>
__global__ void reduceRowsPerBlockKernel(const typename Op::In* source,
                                         typename Op::Out* destination,
                                         size_t rows,
                                         size_t rowLength)
{
    __shared__ typename Op::Acc sharedValues[g_kThreadsPerBlock];

    // `row` depends only on the block index, so every thread of a block runs the same iterations
    // and reaches the same barriers.
    for (size_t row = blockIdx.x; row < rows; row += gridDim.x)
    {
        const typename Op::In* rowSource = source + row * rowLength;
        typename Op::Acc result = Op::identity(rowSource);
        for (size_t i = threadIdx.x; i < rowLength; i += blockDim.x)
        {
            result = Op::combine(result, Op::load(rowSource[i]));
        }
        result = blockReduce<Op>(result, sharedValues);

        if (threadIdx.x == 0)
        {
            destination[row] = Op::store(result);
        }
        // Every thread has read sharedValues[0] in blockReduce; wait before the next row overwrites it.
        __syncthreads();
    }
}

template <typename Op>
void launchRows(const void* source, void* destination, size_t rows, size_t rowLength, cudaStream_t stream)
{
    const auto* typedSource = static_cast<const typename Op::In*>(source);
    auto* typedDestination = static_cast<typename Op::Out*>(destination);
    if (rowLength <= g_kRowLengthPerThread)
    {
        const size_t blocks = std::min((rows + g_kThreadsPerBlock - 1) / g_kThreadsPerBlock, g_kMaxBlocks);
        reduceRowsPerThreadKernel<Op><<<static_cast<unsigned int>(blocks), g_kThreadsPerBlock, 0, stream>>>(
            typedSource, typedDestination, rows, rowLength);
    }
    else
    {
        const size_t blocks = std::min(rows, g_kMaxBlocks);
        reduceRowsPerBlockKernel<Op><<<static_cast<unsigned int>(blocks), g_kThreadsPerBlock, 0, stream>>>(
            typedSource, typedDestination, rows, rowLength);
    }
}

template <typename T>
cudaError_t launchKernel(
    const void* source, void* destination, size_t rows, size_t rowLength, ReduceOp operation, cudaStream_t stream)
{
    switch (operation)
    {
    case ReduceOp::eAll:
    case ReduceOp::eAny:
    case ReduceOp::eMin:
    case ReduceOp::eMax:
    case ReduceOp::eSum:
    case ReduceOp::eProd:
        break;
    default:
        // operation crosses the shared-library boundary as an int32_t (see reduceOpFunction below), so an
        // out-of-range value is representable. Report it rather than leaving destination
        // uninitialized: no kernel would otherwise run, and cudaGetLastError() would report success.
        return cudaErrorInvalidValue;
    }
    // A launch needs at least one block, and there is nothing to write without a row. An empty row
    // still launches: each of its results is the reduction's identity.
    if (rows == 0)
    {
        return cudaSuccess;
    }
    switch (operation)
    {
    case ReduceOp::eAll:
        launchRows<AllAnyOp<T, true>>(source, destination, rows, rowLength, stream);
        break;
    case ReduceOp::eAny:
        launchRows<AllAnyOp<T, false>>(source, destination, rows, rowLength, stream);
        break;
    case ReduceOp::eMin:
        launchRows<MinMaxOp<T, true>>(source, destination, rows, rowLength, stream);
        break;
    case ReduceOp::eMax:
        launchRows<MinMaxOp<T, false>>(source, destination, rows, rowLength, stream);
        break;
    case ReduceOp::eSum:
        launchRows<SumProdOp<T, true>>(source, destination, rows, rowLength, stream);
        break;
    case ReduceOp::eProd:
        launchRows<SumProdOp<T, false>>(source, destination, rows, rowLength, stream);
        break;
    }
    return cudaGetLastError();
}

} // namespace


ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT cudaError_t reduceOpFunction(const void* source,
                                                                 void* destination,
                                                                 size_t rows,
                                                                 size_t rowLength,
                                                                 int32_t kind,
                                                                 int32_t operation,
                                                                 cudaStream_t stream)
{
    return Dtype::dispatchByKind(
        static_cast<Dtype::Kind>(kind),
        [&](auto sample) -> cudaError_t
        {
            using T = decltype(sample);
            return launchKernel<T>(source, destination, rows, rowLength, static_cast<ReduceOp>(operation), stream);
        });
}
