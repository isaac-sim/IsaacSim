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
// Compiled by nvcc into the standalone `isaacsim-common-math-cuda-kernels` shared library.
// Never linked into `isaacsim-common-math` itself -- see CudaKernel.hpp.

#include "details/KernelExport.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>

namespace
{

constexpr int g_kThreadsPerBlock = 256;

// Block-wide tree reduction of one double per thread, mirroring blockReduce() in array's
// ReduceOp.cu. Called once per component below, reusing one shared buffer; callers must
// __syncthreads() between calls so one call's readers don't race the next call's writers.
__device__ __forceinline__ double blockSum(double value, double* shared)
{
    const int threadId = static_cast<int>(threadIdx.x);
    shared[threadId] = value;
    __syncthreads();

    for (int stride = g_kThreadsPerBlock / 2; stride > 0; stride >>= 1)
    {
        if (threadId < stride)
        {
            shared[threadId] += shared[threadId + stride];
        }
        __syncthreads();
    }
    return shared[0];
}

// Single block, grid-stride loop: each thread strides the whole batch accumulating a local
// sign-aligned sum, so there is no count-vs-thread-count limit (unlike one-thread-per-row).
// Matches averageQuaternions() on the host: normalize before summing, align signs against the
// first element (recomputed per-thread rather than broadcast -- cheaper than the extra sync),
// normalize the final sum. count >= 1 is enforced below; the host also rejects an empty batch.
__global__ void quaternionAverageKernel(const double* source, double* destination, size_t count)
{
    __shared__ double shared[g_kThreadsPerBlock];
    const int threadId = static_cast<int>(threadIdx.x);

    double referenceX = source[0];
    double referenceY = source[1];
    double referenceZ = source[2];
    double referenceW = source[3];
    const double referenceLength =
        sqrt(referenceX * referenceX + referenceY * referenceY + referenceZ * referenceZ + referenceW * referenceW);
    if (referenceLength == 0.0)
    {
        referenceX = 0.0;
        referenceY = 0.0;
        referenceZ = 0.0;
        referenceW = 1.0;
    }
    else
    {
        referenceX /= referenceLength;
        referenceY /= referenceLength;
        referenceZ /= referenceLength;
        referenceW /= referenceLength;
    }

    double localSumX = 0.0;
    double localSumY = 0.0;
    double localSumZ = 0.0;
    double localSumW = 0.0;
    for (size_t i = threadId; i < count; i += blockDim.x)
    {
        double x = source[i * 4];
        double y = source[i * 4 + 1];
        double z = source[i * 4 + 2];
        double w = source[i * 4 + 3];
        const double length = sqrt(x * x + y * y + z * z + w * w);
        if (length == 0.0)
        {
            x = 0.0;
            y = 0.0;
            z = 0.0;
            w = 1.0;
        }
        else
        {
            x /= length;
            y /= length;
            z /= length;
            w /= length;
        }
        const double alignment = x * referenceX + y * referenceY + z * referenceZ + w * referenceW;
        const double sign = alignment >= 0.0 ? 1.0 : -1.0;
        localSumX += sign * x;
        localSumY += sign * y;
        localSumZ += sign * z;
        localSumW += sign * w;
    }

    const double sumX = blockSum(localSumX, shared);
    __syncthreads();
    const double sumY = blockSum(localSumY, shared);
    __syncthreads();
    const double sumZ = blockSum(localSumZ, shared);
    __syncthreads();
    const double sumW = blockSum(localSumW, shared);

    if (threadId == 0)
    {
        const double length = sqrt(sumX * sumX + sumY * sumY + sumZ * sumZ + sumW * sumW);
        if (length == 0.0)
        {
            destination[0] = 0.0;
            destination[1] = 0.0;
            destination[2] = 0.0;
            destination[3] = 1.0;
        }
        else
        {
            destination[0] = sumX / length;
            destination[1] = sumY / length;
            destination[2] = sumZ / length;
            destination[3] = sumW / length;
        }
    }
}

} // namespace

ISAACSIM_COMMON_MATH_KERNEL_EXPORT cudaError_t
quaternionAverageFn(const void* source, void* destination, size_t count, cudaStream_t stream)
{
    // Empty batch: the kernel reads row 0 unconditionally, so a zero count would be a device read
    // through a zero-byte allocation. Sibling entry points defend their own count the same way.
    if (count == 0)
    {
        return cudaErrorInvalidValue;
    }
    quaternionAverageKernel<<<1, g_kThreadsPerBlock, 0, stream>>>(
        static_cast<const double*>(source), static_cast<double*>(destination), count);
    return cudaGetLastError();
}
