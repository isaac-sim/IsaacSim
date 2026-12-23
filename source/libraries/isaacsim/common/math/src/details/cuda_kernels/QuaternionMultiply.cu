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

// Composes two rotations with the Hamilton product. The right operand (b) applies first, matching
// composeQuaternions() on the host.
__global__ void quaternionMultiplyKernel(
    const double* a, size_t aCount, const double* b, size_t bCount, double* destination, size_t count)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i >= count)
    {
        return;
    }
    const size_t ai = (aCount == 1 ? 0 : i) * 4;
    const size_t bi = (bCount == 1 ? 0 : i) * 4;
    const double ax = a[ai];
    const double ay = a[ai + 1];
    const double az = a[ai + 2];
    const double aw = a[ai + 3];
    const double bx = b[bi];
    const double by = b[bi + 1];
    const double bz = b[bi + 2];
    const double bw = b[bi + 3];

    destination[i * 4] = aw * bx + ax * bw + ay * bz - az * by;
    destination[i * 4 + 1] = aw * by - ax * bz + ay * bw + az * bx;
    destination[i * 4 + 2] = aw * bz + ax * by - ay * bx + az * bw;
    destination[i * 4 + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

} // namespace

ISAACSIM_COMMON_MATH_KERNEL_EXPORT cudaError_t quaternionMultiplyFn(
    const void* a, size_t aCount, const void* b, size_t bCount, void* destination, size_t count, cudaStream_t stream)
{
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    quaternionMultiplyKernel<<<blocks, threadsPerBlock, 0, stream>>>(static_cast<const double*>(a), aCount,
                                                                     static_cast<const double*>(b), bCount,
                                                                     static_cast<double*>(destination), count);
    return cudaGetLastError();
}
