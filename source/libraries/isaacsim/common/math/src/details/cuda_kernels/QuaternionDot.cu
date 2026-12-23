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

__global__ void quaternionDotKernel(
    const double* a, size_t aCount, const double* b, size_t bCount, double* destination, size_t count)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i >= count)
    {
        return;
    }
    const size_t ai = (aCount == 1 ? 0 : i) * 4;
    const size_t bi = (bCount == 1 ? 0 : i) * 4;
    destination[i] = a[ai] * b[bi] + a[ai + 1] * b[bi + 1] + a[ai + 2] * b[bi + 2] + a[ai + 3] * b[bi + 3];
}

} // namespace

ISAACSIM_COMMON_MATH_KERNEL_EXPORT cudaError_t quaternionDotFn(
    const void* a, size_t aCount, const void* b, size_t bCount, void* destination, size_t count, cudaStream_t stream)
{
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    quaternionDotKernel<<<blocks, threadsPerBlock, 0, stream>>>(static_cast<const double*>(a), aCount,
                                                                static_cast<const double*>(b), bCount,
                                                                static_cast<double*>(destination), count);
    return cudaGetLastError();
}
