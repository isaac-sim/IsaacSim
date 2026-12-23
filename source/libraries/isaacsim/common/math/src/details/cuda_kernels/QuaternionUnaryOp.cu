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

#include "details/CudaKernel.hpp"
#include "details/KernelExport.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime_api.h>

using isaacsim::common::math::details::QuaternionUnaryOp;

namespace
{

__global__ void quaternionUnaryOpKernel(const double* source, double* destination, size_t count, QuaternionUnaryOp operation)
{
    const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (i >= count)
    {
        return;
    }
    const double x = source[i * 4];
    const double y = source[i * 4 + 1];
    const double z = source[i * 4 + 2];
    const double w = source[i * 4 + 3];

    switch (operation)
    {
    case QuaternionUnaryOp::eNormalize:
    {
        const double length = sqrt(x * x + y * y + z * z + w * w);
        if (length == 0.0)
        {
            destination[i * 4] = 0.0;
            destination[i * 4 + 1] = 0.0;
            destination[i * 4 + 2] = 0.0;
            destination[i * 4 + 3] = 1.0;
        }
        else
        {
            destination[i * 4] = x / length;
            destination[i * 4 + 1] = y / length;
            destination[i * 4 + 2] = z / length;
            destination[i * 4 + 3] = w / length;
        }
        break;
    }
    case QuaternionUnaryOp::eConjugate:
        destination[i * 4] = -x;
        destination[i * 4 + 1] = -y;
        destination[i * 4 + 2] = -z;
        destination[i * 4 + 3] = w;
        break;
    case QuaternionUnaryOp::eInverse:
    {
        const double squared = x * x + y * y + z * z + w * w;
        // Zero length has no inverse; report the identity, as eNormalize does.
        const double scale = squared == 0.0 ? 0.0 : 1.0 / squared;
        destination[i * 4] = -x * scale;
        destination[i * 4 + 1] = -y * scale;
        destination[i * 4 + 2] = -z * scale;
        destination[i * 4 + 3] = squared == 0.0 ? 1.0 : w * scale;
        break;
    }
    }
}

} // namespace

ISAACSIM_COMMON_MATH_KERNEL_EXPORT cudaError_t
quaternionUnaryOpFn(const void* source, void* destination, size_t count, int32_t operation, cudaStream_t stream)
{
    // operation crosses the .so boundary as an int32_t, so an out-of-range value is representable;
    // the kernel's switch would then match nothing, leaving destination uninitialized but success.
    if (operation != static_cast<int32_t>(QuaternionUnaryOp::eNormalize) &&
        operation != static_cast<int32_t>(QuaternionUnaryOp::eConjugate) &&
        operation != static_cast<int32_t>(QuaternionUnaryOp::eInverse))
    {
        return cudaErrorInvalidValue;
    }
    if (count == 0)
    {
        return cudaSuccess;
    }
    constexpr int threadsPerBlock = 256;
    const int blocks = static_cast<int>((count + threadsPerBlock - 1) / threadsPerBlock);
    quaternionUnaryOpKernel<<<blocks, threadsPerBlock, 0, stream>>>(
        static_cast<const double*>(source), static_cast<double*>(destination), count,
        static_cast<QuaternionUnaryOp>(operation));
    return cudaGetLastError();
}
