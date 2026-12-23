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

#include "details/KernelExport.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>

namespace
{

__global__ void indexedCopyKernel(const float* source,
                                  float* destination,
                                  const int64_t* sourceIndices,
                                  const int64_t* destinationIndices,
                                  const float* scales,
                                  size_t count)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i < count)
    {
        destination[destinationIndices[i]] = source[sourceIndices[i]] * scales[i];
    }
}

} // namespace

ISAACSIM_COMMON_ARRAY_KERNEL_EXPORT cudaError_t indexedCopyFunction(const float* source,
                                                                    float* destination,
                                                                    const int64_t* sourceIndices,
                                                                    const int64_t* destinationIndices,
                                                                    const float* scales,
                                                                    size_t count,
                                                                    cudaStream_t stream)
{
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    static_cast<void>(cudaGetLastError());
    indexedCopyKernel<<<blocks, threadsPerBlock, 0, stream>>>(
        source, destination, sourceIndices, destinationIndices, scales, count);
    return cudaGetLastError();
}
